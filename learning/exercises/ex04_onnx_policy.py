"""Exercise 4 — Make an ONNX "policy" robotd would accept, and time it.

Stage: 05-training / 06-codebase-tour

Training happens in PyTorch; the robot runs ONNX Runtime from Rust. The contract
between the two (see docs/policy-manifest.md and duck-control/src/policy.rs):

    input  "obs"      float32 [1, 61]
    output "actions"  float32 [1, 14]   (robotd also accepts the first output)

robotd checks the shapes at LOAD time and refuses anything else, e.g.
"observation width is 51, expected 61".

This script builds an untrained MLP of the same shape an rsl_rl actor has,
exports it, validates it the way robotd does, and measures inference latency
against the 20 ms tick budget.

Run:  python3 ex04_onnx_policy.py        (needs torch, onnx, onnxruntime)
"""

import time

import numpy as np
import onnxruntime as ort
import torch
from torch import nn

OBS_LEN, ACTION_LEN = 61, 14


class Actor(nn.Module):
    """Shape of a typical PPO actor: MLP with ELU, plus observation normalisation.

    microduck_rl bakes its running observation normaliser INTO the exported ONNX,
    so the robot feeds raw observations. Mirror that here with fixed mean/std.
    """

    def __init__(self, hidden=(256, 128, 128)):
        super().__init__()
        self.register_buffer("obs_mean", torch.zeros(OBS_LEN))
        self.register_buffer("obs_std", torch.ones(OBS_LEN))
        layers, width = [], OBS_LEN
        for h in hidden:
            layers += [nn.Linear(width, h), nn.ELU()]
            width = h
        layers.append(nn.Linear(width, ACTION_LEN))
        self.net = nn.Sequential(*layers)

    def forward(self, obs):
        return self.net((obs - self.obs_mean) / (self.obs_std + 1e-8))


def validate_like_robotd(path):
    sess = ort.InferenceSession(path, providers=["CPUExecutionProvider"])
    inputs = {i.name: i.shape for i in sess.get_inputs()}
    outputs = {o.name: o.shape for o in sess.get_outputs()}
    assert "obs" in inputs, f"robotd feeds an input called 'obs'; got {list(inputs)}"
    assert inputs["obs"][-1] == OBS_LEN, f"observation width is {inputs['obs'][-1]}, expected {OBS_LEN}"
    out_name = "actions" if "actions" in outputs else next(iter(outputs))
    assert outputs[out_name][-1] == ACTION_LEN, f"action width {outputs[out_name][-1]}, expected {ACTION_LEN}"
    # robotd also runs a warm-up inference on an all-zero observation.
    out = sess.run([out_name], {"obs": np.zeros((1, OBS_LEN), np.float32)})[0]
    assert np.all(np.isfinite(out)), "non-finite actions"
    return sess, out_name


def main():
    torch.manual_seed(0)
    actor = Actor().eval()
    path = "ex04_policy.onnx"
    torch.onnx.export(
        actor,
        torch.zeros(1, OBS_LEN),
        path,
        input_names=["obs"],
        output_names=["actions"],
        opset_version=17,
    )
    print(f"exported {path}")

    sess, out_name = validate_like_robotd(path)
    print("validated: obs[1,61] -> actions[1,14]  OK")

    obs = np.random.default_rng(0).standard_normal((1, OBS_LEN)).astype(np.float32)
    torch_out = actor(torch.from_numpy(obs)).detach().numpy()
    onnx_out = sess.run([out_name], {"obs": obs})[0]
    print(f"max |torch - onnx| = {np.abs(torch_out - onnx_out).max():.2e}  (should be ~1e-6)")

    n = 2000
    t0 = time.perf_counter()
    for _ in range(n):
        sess.run([out_name], {"obs": obs})
    per_call_ms = (time.perf_counter() - t0) / n * 1000
    print(f"inference: {per_call_ms:.3f} ms per call on this machine; the robot's tick is 20 ms")

    # --- Your turn -------------------------------------------------------
    # 1. Export with a 51-wide input and watch validate_like_robotd refuse it.
    # 2. Copy ex04_policy.onnx next to the duck-sim params and point a slot at
    #    it (docs/robot/simulation.md). The duck will flail — it is untrained —
    #    but you will have exercised the whole load path.
    # 3. Look at duck-control/tests/fixtures/*.onnx: each is a deliberately
    #    broken policy that a test proves robotd rejects.


if __name__ == "__main__":
    main()
