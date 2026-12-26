<script lang="ts">
  // Control rows 01 to 08: autonomy, opponent count, recording, field, camera, behavior mode, auto
  // tracking, sticks.
  import {
    ReinitFieldSchema,
    SetAutoTrackingSchema,
    SetAutonomySchema,
    SetBehaviorModeSchema,
    SetOpponentCountSchema,
    SetRecordingSchema,
  } from "../generated/msg/auto_battlebot/msg/command/command_pb";
  import { BehaviorMode } from "../generated/msg/auto_battlebot/msg/common_pb";
  import { status } from "../lib/status.svelte";
  import { formatDuration } from "../lib/time";
  import CameraTile from "./CameraTile.svelte";
  import Toggle from "./Toggle.svelte";

  let { compact = false }: { compact?: boolean } = $props();

  const sys = $derived(status.system);
  const live = $derived(status.appUp && sys !== null);

  // Which command is waiting on its ack, so its control can't be double-sent.
  let busy = $state<string | null>(null);

  async function run(key: string, fn: () => Promise<unknown>) {
    if (busy) return;
    busy = key;
    try {
      await fn();
    } finally {
      busy = null;
    }
  }

  // The radio's autonomy (trainer) switch: whether what we send reaches the wheels. The toggle
  // above is the app's own enable; both have to be on for the robot to drive itself.
  const radioSwitch = $derived.by(() => {
    if (!live || !sys) return { text: "RADIO SWITCH --", on: false };
    if (sys.autonomySwitchOn === undefined) return { text: "NO RADIO SWITCH", on: false };
    return sys.autonomySwitchOn
      ? { text: `RADIO SWITCH ON · ${formatDuration(sys.autonomyOnS)}`, on: true }
      : { text: "RADIO SWITCH OFF", on: false };
  });

  const MODES = [
    [BehaviorMode.ATTACK, "ATTACK"],
    [BehaviorMode.RUN_AWAY, "RUN AWAY"],
  ] as const;

  // What picks the target. Off, the target is held where the last tap on a view put it.
  const tracking = $derived.by(() => {
    if (!live || !sys) return { text: "--", on: false };
    if (sys.autoTracking) {
      return {
        text: sys.behaviorMode === BehaviorMode.RUN_AWAY ? "SAFEST POINT" : "NEAREST OPPONENT",
        on: true,
      };
    }
    const t = status.tracks?.target;
    const held = t?.manual ? `HELD AT ${fmt(t.x)}, ${fmt(t.y)} M` : "HELD";
    return { text: `${held} · TAP A VIEW`, on: false };
  });

  function bar(v: number | undefined) {
    const x = Math.max(-1, Math.min(1, v ?? 0));
    return { left: 50 + Math.min(0, x) * 50, width: Math.abs(x) * 50, x };
  }
  const lin = $derived(bar(status.sticks?.linear));
  const ang = $derived(bar(status.sticks?.angular));
  const fmt = (x: number) => (x >= 0 ? "+" : "−") + Math.abs(x).toFixed(2);
</script>

<div class="rows" class:compact>
  <div class="row">
    <span class="rownum">01</span>
    <span class="body">
      <span class="label">AUTONOMY</span>
      <span class="state">{sys ? (sys.autonomyEnabled ? "ON" : "OFF") : "--"}</span>
      <span class="sub mono" class:on={radioSwitch.on}>
        <span class="subdot"></span>{radioSwitch.text}
      </span>
    </span>
    <Toggle
      label="Autonomy"
      on={sys?.autonomyEnabled ?? false}
      disabled={!live || busy !== null}
      onchange={(enabled) => run("autonomy", () => status.command(SetAutonomySchema, { enabled }))}
    />
  </div>

  <div class="row">
    <span class="rownum">02</span>
    <span class="body">
      <span class="label">OPPONENTS</span>
      <span class="state">{sys?.selectedOpponentCount ?? "--"}</span>
    </span>
    <div class="seg" role="group" aria-label="Opponent count">
      {#each [1, 2, 3] as count (count)}
        <button
          class="opp"
          aria-pressed={sys?.selectedOpponentCount === count}
          disabled={!live || busy !== null}
          onclick={() => run("opponents", () => status.command(SetOpponentCountSchema, { count }))}
          >{count}</button
        >
      {/each}
    </div>
  </div>

  <div class="row">
    <span class="rownum">03</span>
    <span class="body">
      <span class="label">RECORDING</span>
      <span class="state rec">
        <span class="recdot" class:on={status.recording}></span>
        {sys ? (status.recording ? "ON" : "OFF") : "--"}
      </span>
    </span>
    <Toggle
      label="Recording"
      on={status.recording}
      disabled={!live || busy !== null}
      onchange={(enabled) =>
        run("recording", () => status.command(SetRecordingSchema, { enabled }))}
    />
  </div>

  <div class="row">
    <span class="rownum">04</span>
    <span class="body">
      <span class="label">FIELD</span>
      <span class="state">{sys ? (sys.initialized ? "READY" : "NOT READY") : "--"}</span>
    </span>
    <button
      class="btn"
      disabled={!live || busy !== null}
      onclick={() => run("field", () => status.command(ReinitFieldSchema, {}))}>RE-INIT</button
    >
  </div>

  <CameraTile {compact} />

  <div class="row">
    <span class="rownum">06</span>
    <span class="body">
      <span class="label">BEHAVIOR MODE</span>
      <div class="seg wide" role="group" aria-label="Behavior mode">
        {#each MODES as [mode, text] (mode)}
          <button
            aria-pressed={sys?.behaviorMode === mode}
            disabled={!live || busy !== null}
            onclick={() =>
              run("behaviorMode", () => status.command(SetBehaviorModeSchema, { mode }))}
            >{text}</button
          >
        {/each}
      </div>
    </span>
  </div>

  <div class="row">
    <span class="rownum">07</span>
    <span class="body">
      <span class="label">AUTO TRACKING</span>
      <span class="state">{sys ? (sys.autoTracking ? "ON" : "OFF") : "--"}</span>
      <span class="sub mono" class:on={tracking.on} class:manual={live && !tracking.on}>
        <span class="subdot"></span>{tracking.text}
      </span>
    </span>
    <Toggle
      label="Auto tracking"
      on={sys?.autoTracking ?? true}
      disabled={!live || busy !== null}
      onchange={(enabled) =>
        run("autoTracking", () => status.command(SetAutoTrackingSchema, { enabled }))}
    />
  </div>

  <div class="sticks">
    <span class="sticks-head">
      <span class="rownum">08</span>
      <span class="label">STICKS · OUR ROBOT</span>
    </span>
    {#each [["LIN", lin], ["ANG", ang]] as const as [name, b] (name)}
      <div class="stick">
        <span class="label muted axis">{name}</span>
        <div class="track">
          <div class="fill" style:left="{b.left}%" style:width="{b.width}%"></div>
          <div class="zero"></div>
        </div>
        <span class="mono num">{status.sticks ? fmt(b.x) : "--"}</span>
      </div>
    {/each}
  </div>
</div>

<style>
  .rows {
    display: flex;
    flex-direction: column;
  }
  .row {
    display: flex;
    align-items: center;
    gap: 16px;
    height: 92px;
    padding: 0 28px;
    border-bottom: 1px solid var(--ink);
  }
  .compact .row {
    gap: 12px;
    height: 80px;
    padding: 0 16px;
  }
  .rownum {
    width: 20px;
    flex-shrink: 0;
  }
  .compact .rownum {
    width: 18px;
  }
  .body {
    flex-grow: 1;
    min-width: 0;
    display: flex;
    flex-direction: column;
    gap: 8px;
  }
  .sub {
    display: flex;
    align-items: center;
    gap: 6px;
    font-size: 12px;
    font-weight: 600;
    letter-spacing: 0.04em;
    color: var(--muted);
    white-space: nowrap;
  }
  .subdot {
    width: 8px;
    height: 8px;
    flex-shrink: 0;
    border: 1.5px solid var(--muted);
    border-radius: 50%;
  }
  .sub.on {
    color: var(--green);
  }
  .sub.on .subdot {
    background: var(--green);
    border-color: var(--green);
  }
  .sub.manual {
    color: var(--amber);
  }
  .sub.manual .subdot {
    background: var(--amber);
    border-color: var(--amber);
  }
  .sub {
    overflow: hidden;
    text-overflow: ellipsis;
  }
  .seg.wide {
    width: 100%;
  }
  .seg.wide > button {
    flex: 1;
  }
  .state {
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
  }
  .rec {
    display: flex;
    align-items: center;
    gap: 10px;
  }
  .recdot {
    width: 10px;
    height: 10px;
    flex-shrink: 0;
  }
  .recdot.on {
    background: var(--red);
  }
  .opp {
    width: 46px;
  }
  .compact .opp {
    width: 44px;
  }

  .sticks {
    display: flex;
    flex-direction: column;
    gap: 14px;
    padding: 22px 28px;
  }
  .compact .sticks {
    padding: 18px 16px;
    border-bottom: 2px solid var(--ink);
  }
  .sticks-head {
    display: flex;
    gap: 16px;
    align-items: baseline;
  }
  .compact .sticks-head {
    gap: 12px;
  }
  .stick {
    display: flex;
    align-items: center;
    gap: 12px;
    padding-left: 36px;
  }
  .compact .stick {
    padding-left: 30px;
  }
  .axis {
    width: 36px;
    flex-shrink: 0;
  }
  .track {
    position: relative;
    flex-grow: 1;
    height: 10px;
    border: 1px solid var(--ink);
  }
  .fill {
    position: absolute;
    top: 0;
    height: 8px;
    background: var(--ink);
  }
  .zero {
    position: absolute;
    left: 50%;
    top: -5px;
    width: 1px;
    height: 18px;
    background: var(--ink);
  }
  .num {
    width: 52px;
    flex-shrink: 0;
    text-align: right;
    font-size: 14px;
    font-weight: 600;
  }
</style>
