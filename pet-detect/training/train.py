#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = [
#   "torch>=2.2",
#   "numpy",
#   "onnx",
#   "onnxscript",
# ]
# ///
"""Train the petting classifier.

Features are extracted by the `pet-features` Rust binary so that the training
features exactly match what the runtime computes — no risk of a Python/Rust
log-mel discrepancy biasing the model.

Run from the repo root:
    cargo build --release -p pet-detect --bin pet-features
    uv run training/train.py
"""
from __future__ import annotations

import os
import subprocess
from pathlib import Path

import numpy as np
import onnx
import torch
from torch import nn
from torch.utils.data import DataLoader, TensorDataset

REPO = Path(__file__).resolve().parent.parent
DATA = REPO / "data"
MODEL_OUT = Path(os.environ.get("PET_MODEL_OUT", REPO / "models" / "pet_detect.onnx"))
EPOCHS = 300
# Stop once the held-out loss has not improved for this many epochs.
PATIENCE = 40
# The workspace root is two levels up (pet-detect/training/ -> repo).
FEATURES_BIN = REPO.parent / "target" / "release" / "pet-features"

# Must match src/lib.rs.
N_MELS = 40
WINDOW_FRAMES = 100
BLOCK_BYTES = N_MELS * WINDOW_FRAMES * 4  # f32 LE


def extract_blocks(wav: Path) -> np.ndarray:
    """Run the Rust pet-features bin on `wav`, return [N, N_MELS, WINDOW_FRAMES] f32."""
    res = subprocess.run(
        [str(FEATURES_BIN), str(wav)],
        capture_output=True,
        check=True,
    )
    raw = res.stdout
    if len(raw) % BLOCK_BYTES != 0:
        raise RuntimeError(f"{wav}: feature byte count {len(raw)} not divisible by {BLOCK_BYTES}")
    n = len(raw) // BLOCK_BYTES
    arr = np.frombuffer(raw, dtype=np.float32).reshape(n, N_MELS, WINDOW_FRAMES).copy()
    return arr


# One file in this many is held out for validation, per label. Held out whole: windows overlap,
# so splitting windows at random puts near-copies of validation windows in training and the
# accuracy it reports means nothing.
VAL_EVERY = 5


def load_class(label_dir: Path, label: int):
    """(train X, train y, val X, val y, val file names) for one label."""
    wavs = sorted(label_dir.glob("*.wav"))
    if not wavs:
        raise RuntimeError(f"no wavs in {label_dir}")
    # Every VAL_EVERY-th file, starting mid-way, so validation spans the session, not one end.
    val = {w for i, w in enumerate(wavs) if i % VAL_EVERY == VAL_EVERY // 2}
    tr = [extract_blocks(w) for w in wavs if w not in val]
    va = [extract_blocks(w) for w in wavs if w in val]
    Xtr = np.concatenate(tr, axis=0)
    Xva = np.concatenate(va, axis=0) if va else np.zeros((0, N_MELS, WINDOW_FRAMES), np.float32)
    print(f"  {label_dir.name}: {Xtr.shape[0]} train / {Xva.shape[0]} val windows "
          f"from {len(wavs) - len(val)} / {len(val)} file(s)")
    return (Xtr, np.full(len(Xtr), label, np.int64),
            Xva, np.full(len(Xva), label, np.int64), sorted(w.name for w in val))


class TinyAudioCNN(nn.Module):
    def __init__(self) -> None:
        super().__init__()
        self.net = nn.Sequential(
            nn.Conv2d(1, 8, kernel_size=3, padding=1),
            nn.BatchNorm2d(8),
            nn.ReLU(),
            nn.MaxPool2d(2),
            nn.Conv2d(8, 16, kernel_size=3, padding=1),
            nn.BatchNorm2d(16),
            nn.ReLU(),
            nn.AdaptiveAvgPool2d(1),
            nn.Flatten(),
            nn.Linear(16, 2),
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        # x: [B, 1, N_MELS, WINDOW_FRAMES]
        return torch.softmax(self.net(x), dim=1)


def main() -> None:
    if not FEATURES_BIN.exists():
        raise SystemExit(f"missing {FEATURES_BIN} — run `cargo build --release -p pet-detect --bin pet-features` first")

    print("Extracting features...")
    Xn, yn, Xnv, ynv, vn = load_class(DATA / "normal", 0)
    Xp, yp, Xpv, ypv, vp = load_class(DATA / "petting", 1)
    print(f"  held out: {', '.join(vn + vp)}")
    Xtr = np.concatenate([Xn, Xp], axis=0)[:, None, :, :]  # add channel dim
    ytr = np.concatenate([yn, yp], axis=0)
    Xva = np.concatenate([Xnv, Xpv], axis=0)[:, None, :, :]
    yva = np.concatenate([ynv, ypv], axis=0)

    # Per-dataset mean/std normalization. Stored in the ONNX as a Sub/Div is overkill;
    # since features.rs and detect.rs share lib.rs, we normalize inside training only —
    # the model will learn batch-norm offsets to absorb it. Keep features unnormalized
    # to avoid train/infer drift.

    print(f"Train: {Xtr.shape[0]}  Val: {Xva.shape[0]}")
    torch.manual_seed(42)
    # The labels are rarely balanced (an hour of the duck living, minutes of petting):
    # weight the loss so each label counts the same.
    counts = np.bincount(ytr, minlength=2).astype(np.float32)
    class_w = torch.from_numpy(counts.sum() / (2 * counts))

    device = "cuda" if torch.cuda.is_available() else "cpu"
    model = TinyAudioCNN().to(device)
    opt = torch.optim.Adam(model.parameters(), lr=1e-3)

    tr_loader = DataLoader(
        TensorDataset(torch.from_numpy(Xtr), torch.from_numpy(ytr)),
        batch_size=32,
        shuffle=True,
    )
    Xva_t = torch.from_numpy(Xva).to(device)
    yva_t = torch.from_numpy(yva).to(device)

    class_w = class_w.to(device)
    best = (float("inf"), None, 0)
    for epoch in range(EPOCHS):
        model.train()
        total = 0.0
        for xb, yb in tr_loader:
            xb, yb = xb.to(device), yb.to(device)
            opt.zero_grad()
            probs = model(xb)
            # CrossEntropy expects logits; our forward applies softmax, so use NLL on log(probs).
            loss = nn.functional.nll_loss(torch.log(probs + 1e-8), yb, weight=class_w)
            loss.backward()
            opt.step()
            total += loss.item() * xb.shape[0]
        model.eval()
        with torch.no_grad():
            va_probs = model(Xva_t)
            va_loss = nn.functional.nll_loss(torch.log(va_probs + 1e-8), yva_t, weight=class_w).item()
        if va_loss < best[0]:
            best = (va_loss, {k: v.clone() for k, v in model.state_dict().items()}, epoch)
        if epoch % 10 == 0 or epoch == EPOCHS - 1:
            print(f"epoch {epoch:03d}  train_loss={total / len(tr_loader.dataset):.4f}  val_loss={va_loss:.4f}")
        if epoch - best[2] >= PATIENCE:
            break

    # The epoch that did best on the held-out files, not the last one.
    model.load_state_dict(best[1])
    model.eval()
    with torch.no_grad():
        p = model(Xva_t)[:, 1].cpu().numpy()
    yv = yva
    print(f"best epoch {best[2]}  val_loss={best[0]:.4f}")
    for t in (0.5, 0.85, 0.95):
        tpr = (p[yv == 1] > t).mean() if (yv == 1).any() else float("nan")
        fpr = (p[yv == 0] > t).mean() if (yv == 0).any() else float("nan")
        print(f"  threshold {t:.2f}: petting windows caught {tpr:6.1%}  normal windows flagged {fpr:6.2%}")

    # Export ONNX.
    MODEL_OUT.parent.mkdir(parents=True, exist_ok=True)
    dummy = torch.zeros(1, 1, N_MELS, WINDOW_FRAMES, device=device)
    torch.onnx.export(
        model,
        dummy,
        MODEL_OUT,
        input_names=["input"],
        output_names=["probs"],
        dynamic_axes={"input": {0: "batch"}, "probs": {0: "batch"}},
        opset_version=18,
    )

    # The new dynamo exporter writes weights to a sidecar `.onnx.data` file by
    # default. Consolidate everything back into a single .onnx so the runtime
    # only needs one artifact.
    sidecar = MODEL_OUT.with_suffix(".onnx.data")
    if sidecar.exists():
        m = onnx.load(str(MODEL_OUT), load_external_data=True)
        onnx.save_model(m, str(MODEL_OUT), save_as_external_data=False)
        sidecar.unlink()
    print(f"wrote {MODEL_OUT}")


if __name__ == "__main__":
    main()
