"""Checkpoint -> policy.onnx and encoder.onnx for the rl_policy controller. No simulator, no GPU.

    isaaclab.sh -p /workspace/tron1_training/export.py model_10000.pt output_dir
"""
import os
import sys

import torch
import torch.nn as nn


def mlp(state, prefix):
    """Rebuild an ELU MLP from the weights of an nn.Sequential."""
    ids = sorted({int(k[len(prefix):].split(".")[0]) for k in state if k.startswith(prefix)})
    layers = []
    for i in ids:
        w, b = state[f"{prefix}{i}.weight"], state[f"{prefix}{i}.bias"]
        lin = nn.Linear(w.shape[1], w.shape[0])
        lin.load_state_dict({"weight": w, "bias": b})
        layers += [lin, nn.ELU()]
    return nn.Sequential(*layers[:-1]).eval()


def export(checkpoint, out):
    ck = torch.load(checkpoint, map_location="cpu", weights_only=False)
    os.makedirs(out, exist_ok=True)
    for name, state, prefix in (("policy", ck["model_state_dict"], "actor."),
                                ("encoder", ck["encoder_state_dict"], "encoder.")):
        net = mlp(state, prefix)
        torch.onnx.export(net, torch.zeros(net[0].in_features), os.path.join(out, name + ".onnx"),
                          input_names=["mlp_input"], output_names=["mlp_output"], opset_version=13)


if __name__ == "__main__":
    export(*sys.argv[1:3])
