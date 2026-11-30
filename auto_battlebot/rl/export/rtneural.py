"""PyTorch Dense stacks to RTNeural's JSON model format."""

from __future__ import annotations

import numpy as np
from torch import nn

from auto_battlebot.json_types import JsonObject, ParsedValue, as_dict, as_list

ACTIVATIONS: dict[type[nn.Module], str] = {
    nn.ELU: "elu",
    nn.Tanh: "tanh",
    nn.ReLU: "relu",
    nn.Sigmoid: "sigmoid",
}


def dense_layers(net: nn.Sequential) -> list[tuple[np.ndarray, np.ndarray, str]]:
    """(weight [out, in], bias [out], activation) per Dense layer."""
    layers: list[tuple[np.ndarray, np.ndarray, str]] = []
    modules = list(net)
    i = 0
    while i < len(modules):
        m = modules[i]
        if not isinstance(m, nn.Linear):
            raise ValueError(
                f"unsupported module {type(m).__name__} at {i}; only Linear + activation"
            )
        act = ""
        if i + 1 < len(modules) and type(modules[i + 1]) in ACTIVATIONS:
            act = ACTIVATIONS[type(modules[i + 1])]
            i += 1
        layers.append(
            (m.weight.detach().double().cpu().numpy(), m.bias.detach().double().cpu().numpy(), act)
        )
        i += 1
    return layers


def fold_normalization(
    layers: list[tuple[np.ndarray, np.ndarray, str]], mean: np.ndarray, std: np.ndarray
) -> list[tuple[np.ndarray, np.ndarray, str]]:
    w, b, act = layers[0]
    w2 = w / std[None, :]
    b2 = b - w2 @ mean
    return [(w2, b2, act), *layers[1:]]


def to_json(layers: list[tuple[np.ndarray, np.ndarray, str]]) -> JsonObject:
    in_dim = int(layers[0][0].shape[1])
    return {
        "in_shape": [None, None, in_dim],
        "layers": [
            {
                "type": "dense",
                "activation": act,
                "shape": [None, None, int(w.shape[0])],
                "weights": [w.T.tolist(), b.tolist()],
            }
            for w, b, act in layers
        ],
    }


def run_json(model: ParsedValue, x: np.ndarray) -> np.ndarray:
    """Evaluate an RTNeural JSON model in numpy, the way RTNeural reads it."""
    out = np.asarray(x, dtype=np.float64)
    for entry in as_list(as_dict(model, "model")["layers"], "layers"):
        layer = as_dict(entry, "layer")
        weights = as_list(layer["weights"], "weights")
        kernel = np.asarray(weights[0], dtype=np.float64)
        bias = np.asarray(weights[1], dtype=np.float64)
        out = out @ kernel + bias
        act = layer["activation"]
        if act == "elu":
            out = np.where(out > 0, out, np.expm1(out))
        elif act == "tanh":
            out = np.tanh(out)
        elif act == "relu":
            out = np.maximum(out, 0.0)
        elif act == "sigmoid":
            out = 1.0 / (1.0 + np.exp(-out))
        elif act:
            raise ValueError(f"unknown activation {act!r}")
    return out
