"""Fit the Mr Stabs Mk2 MuJoCo plant to smoothed sysid sessions, then validate on held-out ones."""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import time
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from auto_battlebot.control import plant
from auto_battlebot.json_types import (
    JsonObject,
    JsonValue,
    ParsedTable,
    ParsedValue,
    as_dict,
    as_float,
    as_int,
    as_list,
    as_str,
)
from auto_battlebot.mujoco_sim import greybox, mass_properties, plots, validate
from auto_battlebot.mujoco_sim.actuator import PlantParams
from auto_battlebot.mujoco_sim.fit import (
    PARAM_SPECS,
    STAGES,
    FitResult,
    Simulator,
    StageResult,
    fit,
    params_dict,
    warp_simulator,
    window_errors,
    with_values,
)
from auto_battlebot.mujoco_sim.mjcf import CollisionSet
from auto_battlebot.mujoco_sim.rollout import WarpRollout, rest_height
from auto_battlebot.mujoco_sim.session import (
    MANEUVERS,
    WindowBatch,
    build_batch,
    load_session,
    maneuvers,
)
from auto_battlebot.paths import REPO_ROOT

OUT = REPO_ROOT / "data/calibration/mujoco_sysid"


def _batch(
    paths: list[Path], dt: float, horizon: float, mp: mass_properties.MassProperties
) -> WindowBatch:
    sessions = [load_session(p) for p in paths]
    return build_batch(
        sessions,
        horizon_s=horizon,
        dt=dt,
        track_half_width=mp.track_half_width,
        wheel_radius=mp.wheel_radius,
    )


def _subsample(batch: WindowBatch, limit: int, seed: int) -> WindowBatch:
    """An even random draw from every maneuver and window kind, as far as each one has windows."""
    if len(batch) <= limit:
        return batch
    rng = np.random.default_rng(seed)
    maneuver = maneuvers(batch)
    strata = [
        np.flatnonzero((maneuver == m) & (batch.kind == k))
        for m in MANEUVERS
        for k in ("flat", "nose_lift")
    ]
    strata = [rng.permutation(idx) for idx in strata if idx.size]
    take = [0] * len(strata)
    left = limit
    while left > 0:
        open_ = [j for j, idx in enumerate(strata) if take[j] < idx.size]
        for j in open_[:left]:
            take[j] += 1
        left -= min(len(open_), left)
    keep = np.concatenate([idx[:n] for idx, n in zip(strata, take)])
    return batch.take(np.sort(keep))


def _simulator(mp: mass_properties.MassProperties, collision: CollisionSet, dt: float) -> Simulator:
    return warp_simulator(lambda n, steps: WarpRollout(mp, collision, n, steps, timestep=dt))


def _params_from_json(value: ParsedValue, where: str) -> dict[str, float | bool]:
    return {
        k: v if isinstance(v, bool) else as_float(v, f"{where}.{k}")
        for k, v in as_dict(value, where).items()
    }


def _plant_params(values: dict[str, float | bool]) -> PlantParams:
    return PlantParams().replace(**values)


@dataclass(frozen=True)
class FitStage:
    stage: str
    loss: float
    history: list[float]
    best: dict[str, float | bool]

    @classmethod
    def from_json(cls, data: ParsedTable) -> FitStage:
        return cls(
            stage=as_str(data["stage"], "stage"),
            loss=as_float(data["loss"], "loss"),
            history=[as_float(v, "history") for v in as_list(data["history"], "history")],
            best=_params_from_json(data["best"], "best"),
        )

    def to_json(self) -> JsonObject:
        return {
            "stage": self.stage,
            "loss": self.loss,
            "history": list(self.history),
            "best": dict(self.best),
        }


@dataclass(frozen=True)
class FitRun:
    zero_mode: str
    seed: int
    loss: float
    best: dict[str, float | bool]
    stages: list[FitStage]

    @classmethod
    def from_result(cls, result: FitResult, zero_mode: str, seed: int) -> FitRun:
        stages = [
            FitStage(s.stage, s.loss, list(s.history), params_dict(s.best)) for s in result.stages
        ]
        return cls(zero_mode, seed, result.loss, params_dict(result.best), stages)

    @classmethod
    def from_json(cls, value: ParsedValue) -> FitRun:
        data = as_dict(value, "run")
        return cls(
            zero_mode=as_str(data["zero_mode"], "zero_mode"),
            seed=as_int(data["seed"], "seed"),
            loss=as_float(data["loss"], "loss"),
            best=_params_from_json(data["best"], "best"),
            stages=[FitStage.from_json(as_dict(s, "stage")) for s in as_list(data["stages"])],
        )

    def to_json(self) -> JsonObject:
        return {
            "zero_mode": self.zero_mode,
            "seed": self.seed,
            "loss": self.loss,
            "best": dict(self.best),
            "stages": [s.to_json() for s in self.stages],
        }

    def to_result(self) -> FitResult:
        stages = [
            StageResult(s.stage, _plant_params(s.best), s.loss, list(s.history))
            for s in self.stages
        ]
        return FitResult(_plant_params(self.best), self.loss, stages)


@dataclass(frozen=True)
class GreyboxFit:
    params: dict[str, float]
    cost: float

    @classmethod
    def from_json(cls, value: ParsedValue) -> GreyboxFit:
        data = as_dict(value, "greybox")
        params = {k: as_float(v, k) for k, v in as_dict(data["params"], "params").items()}
        return cls(params, as_float(data["cost"], "cost"))


@dataclass(frozen=True)
class FitDoc:
    sessions: list[str]
    dt: float
    horizon_s: float
    windows: int
    popsize: int
    generations: int
    runs: list[FitRun]
    greybox: GreyboxFit | None = None

    @classmethod
    def from_json(cls, value: JsonValue) -> FitDoc:
        data = as_dict(value, "fit.json")
        return cls(
            sessions=[as_str(p, "sessions") for p in as_list(data["sessions"], "sessions")],
            dt=as_float(data["dt"], "dt"),
            horizon_s=as_float(data["horizon_s"], "horizon_s"),
            windows=as_int(data["windows"], "windows"),
            popsize=as_int(data["popsize"], "popsize"),
            generations=as_int(data["generations"], "generations"),
            runs=[FitRun.from_json(r) for r in as_list(data["runs"], "runs")],
            greybox=GreyboxFit.from_json(data["greybox"]) if "greybox" in data else None,
        )

    def to_json(self) -> JsonObject:
        doc: JsonObject = {
            "sessions": list(self.sessions),
            "dt": self.dt,
            "horizon_s": self.horizon_s,
            "windows": self.windows,
            "popsize": self.popsize,
            "generations": self.generations,
            "runs": [r.to_json() for r in self.runs],
        }
        if self.greybox is not None:
            doc["greybox"] = {"params": dict(self.greybox.params), "cost": self.greybox.cost}
        return doc


def cmd_fit(args: argparse.Namespace) -> None:
    mp = mass_properties.load()
    collision = CollisionSet.load()
    batch = _subsample(
        _batch(args.sessions, args.dt, args.horizon, mp), args.max_windows, args.seed
    )
    n_lift = int((batch.kind == "nose_lift").sum())
    modes = ["brake", "coast"] if args.zero_mode == "both" else [args.zero_mode]
    per_gen = len(batch) * args.popsize * batch.steps
    total = per_gen * args.generations * len(STAGES) * args.restarts * len(modes)
    print(
        f"{len(batch)} windows ({n_lift} nose-lift) from {len(args.sessions)} sessions; "
        f"{len(batch) * args.popsize} worlds per generation; "
        f"up to {total:.3g} rollout-steps"
    )
    simulate = _simulator(mp, collision, args.dt)
    out_dir = args.out or OUT / time.strftime("fit_%Y%m%d_%H%M%S")
    out_dir.mkdir(parents=True, exist_ok=True)
    runs: list[FitRun] = []
    rng = np.random.default_rng(args.seed)
    for mode in modes:
        for r in range(args.restarts):
            names = [s.name for s in PARAM_SPECS]
            start = PlantParams(brake_on_zero=mode == "brake")
            if r > 0:
                start = with_values(start, names, rng.uniform(0.25, 0.75, len(names)))
            seed = args.seed + 1000 * r
            print(f"--- zero mode {mode}, restart {r + 1}/{args.restarts}")
            result = fit(
                simulate,
                batch,
                start=start,
                popsize=args.popsize,
                generations=args.generations,
                seed=seed,
            )
            runs.append(FitRun.from_result(result, mode, seed))
            doc = _fit_doc(args, batch, runs)
            (out_dir / "fit.json").write_text(json.dumps(doc.to_json(), indent=2))
    best_run = min(runs, key=lambda d: d.loss if math.isfinite(d.loss) else math.inf)
    print(f"best: zero mode {best_run.zero_mode}, loss {best_run.loss:.4f}")
    print(json.dumps(best_run.best, indent=2))
    grey, grey_cost = greybox.fit_greybox(batch)
    doc = replace(
        _fit_doc(args, batch, runs), greybox=GreyboxFit(dataclasses.asdict(grey), grey_cost)
    )
    (out_dir / "fit.json").write_text(json.dumps(doc.to_json(), indent=2))
    print(f"wrote {out_dir / 'fit.json'}")
    if args.holdout:
        _validate(out_dir, args.holdout, args.dt, args.horizon)


def _fit_doc(args: argparse.Namespace, batch: WindowBatch, runs: list[FitRun]) -> FitDoc:
    return FitDoc(
        sessions=[str(p) for p in args.sessions],
        dt=args.dt,
        horizon_s=args.horizon,
        windows=len(batch),
        popsize=args.popsize,
        generations=args.generations,
        runs=list(runs),
    )


def _validate(
    fit_dir: Path, holdout: list[Path], dt: float, horizon: float, name: str | None = None
) -> None:
    raw: JsonValue = json.loads((fit_dir / "fit.json").read_text())
    doc = FitDoc.from_json(raw)
    mp = mass_properties.load()
    collision = CollisionSet.load()
    batch = _batch(holdout, dt, horizon, mp)
    results = [r.to_result() for r in doc.runs]
    best = min(results, key=lambda r: r.loss if math.isfinite(r.loss) else math.inf).best
    grey_fields = doc.greybox.params if doc.greybox is not None else {}
    grey = replace(plant.PlantParams(), **grey_fields) if grey_fields else plant.PlantParams()
    simulate = _simulator(mp, collision, dt)
    report: JsonObject = {"holdout": [str(p) for p in holdout], "windows": len(batch)}
    compare = validate.compare_models(simulate, batch, best, grey)
    qpos, record_dt = compare.qpos, compare.record_dt
    report["check1_2_errors"] = compare.errors
    radio = [load_session(p).radio_delay_s for p in holdout]
    radio_vals = [float(v) for v in radio if v is not None]
    report["check3_plausibility"] = validate.plausibility(
        mp, collision, best, float(np.median(radio_vals)) if radio_vals else None, dt
    )
    report["check4_nose_lift"] = validate.nose_lift_agreement(batch, qpos, record_dt)
    report["check5_firmware"] = validate.firmware_closed_loop(
        mp, collision, best, batch, rest_height(mp, collision, dt)
    )
    report["check6_identification"] = validate.identification(results)
    report["check7_closed_loop"] = validate.maneuver_errors(
        batch,
        {
            "open_loop": (qpos, record_dt),
            "closed_loop": validate.closed_loop_replay(
                mp, collision, best, batch, rest_height(mp, collision, dt)
            ),
        },
    )
    out_json = fit_dir / (f"validation_{name}.json" if name else "validation.json")
    out_json.write_text(json.dumps(report, indent=2, default=float))
    print(json.dumps(report, indent=2, default=float))
    print(f"wrote {out_json}")

    plot_dir = fit_dir / (f"plots_{name}" if name else "plots")
    plot_dir.mkdir(exist_ok=True)
    mj_err = window_errors(batch, qpos, record_dt)
    gq, gdt = greybox.predict(batch, grey)
    gb_err = window_errors(batch, gq, gdt)
    plots.plot_loss(doc.runs, plot_dir / "loss.png")
    plots.plot_params(doc.runs, plot_dir / "params.png")
    plots.plot_rollouts(batch, qpos, record_dt, gq, gdt, mj_err, plot_dir / "rollouts.png")
    plots.plot_errors(batch, mj_err, gb_err, plot_dir / "errors.png")
    print(f"wrote {plot_dir}/loss.png, params.png, rollouts.png, errors.png")


def cmd_validate(args: argparse.Namespace) -> None:
    _validate(args.fit_dir, args.holdout, args.dt, args.horizon, args.name)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = parser.add_subparsers(dest="command", required=True)
    p_fit = sub.add_parser("fit", help="staged CMA-ES fit, optionally validating afterwards")
    p_fit.add_argument("sessions", type=Path, nargs="+", help="training session bundles")
    p_fit.add_argument("--holdout", type=Path, nargs="*", default=[], help="held-out bundles")
    p_fit.add_argument("--zero-mode", choices=["brake", "coast", "both"], default="both")
    p_fit.add_argument("--restarts", type=int, default=3)
    p_fit.add_argument("--popsize", type=int, default=128)
    p_fit.add_argument("--generations", type=int, default=40)
    p_fit.add_argument("--max-windows", type=int, default=64)
    p_fit.add_argument("--seed", type=int, default=0)
    p_fit.add_argument("--out", type=Path, default=None)
    p_val = sub.add_parser("validate", help="validate an existing fit on held-out sessions")
    p_val.add_argument("fit_dir", type=Path)
    p_val.add_argument("holdout", type=Path, nargs="+")
    p_val.add_argument(
        "--name", default=None, help="write validation_<name>.json and plots_<name>/ instead"
    )
    for p in (p_fit, p_val):
        p.add_argument("--dt", type=float, default=1e-3, help="MuJoCo timestep")
        p.add_argument("--horizon", type=float, default=1.0, help="window length scored, s")
    args = parser.parse_args()
    {"fit": cmd_fit, "validate": cmd_validate}[args.command](args)


if __name__ == "__main__":
    main()
