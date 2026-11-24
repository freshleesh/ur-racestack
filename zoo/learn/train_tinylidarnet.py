"""TinyLidarNet-style 1D CNN, trained by imitation from `collect_il` data.

Architecture from M. Zarrar, Q. Weng, B. Yerjan, A. Soyyigit, H. Yun, "TinyLidarNet: 2D
LiDAR-based End-to-End Deep Learning Model for F1TENTH Autonomous Racing", IEEE/RSJ IROS
2024 (arXiv 2410.07447), reimplemented from the paper's description (the authors' code has
no license): five Conv1d layers (24, 36, 48, 64, 64 filters; kernels 10, 8, 4, 3, 3;
strides 4, 4, 2, 1, 1; ReLU), then fully connected 100, 50, 10 (ReLU) and 2 outputs (tanh).

Input: 1080 range bins / 10 m, clipped to [0, 1]. Targets: steer / s_max, and speed mapped
from [0, 8] m/s to [-1, 1] (the Rust `tinylidarnet` driver's defaults). Mirror augmentation:
the reversed scan with negated steering. Loss: MSE. CPU only, 8 threads.

Usage: train_tinylidarnet.py <out.onnx> <data.bin> [data.bin ...]
"""
import json, os, sys, time
os.environ.setdefault("CUDA_VISIBLE_DEVICES", "")
import numpy as np
import torch
from torch import nn

S_MAX, V_MAX, CLIP = 0.4189, 8.0, 10.0
torch.set_num_threads(8)
torch.manual_seed(0)
np.random.seed(0)


def load(path):
    with open(path, "rb") as f:
        header = json.loads(f.readline())
        n = header["n_bins"]
        rec = np.dtype([("r", "<u2", (n,)), ("v", "<f4"), ("steer", "<f4"), ("speed", "<f4")])
        data = np.frombuffer(f.read(), dtype=rec)
    return header, data


class TinyLidarNet(nn.Module):
    def __init__(self, n=1080):
        super().__init__()
        self.conv = nn.Sequential(
            nn.Conv1d(1, 24, 10, 4), nn.ReLU(),
            nn.Conv1d(24, 36, 8, 4), nn.ReLU(),
            nn.Conv1d(36, 48, 4, 2), nn.ReLU(),
            nn.Conv1d(48, 64, 3, 1), nn.ReLU(),
            nn.Conv1d(64, 64, 3, 1), nn.ReLU(),
        )
        with torch.no_grad():
            k = self.conv(torch.zeros(1, 1, n)).numel()
        self.fc = nn.Sequential(
            nn.Flatten(), nn.Linear(k, 100), nn.ReLU(), nn.Linear(100, 50), nn.ReLU(),
            nn.Linear(50, 10), nn.ReLU(), nn.Linear(10, 2), nn.Tanh(),
        )

    def forward(self, x):
        return self.fc(self.conv(x))


def main():
    out, paths = sys.argv[1], sys.argv[2:]
    xs, ys, meta = [], [], []
    for p in paths:
        h, d = load(p)
        meta.append(h)
        x = np.clip(d["r"].astype(np.float32) / 1000.0, 0, CLIP) / CLIP
        y = np.stack([d["steer"] / S_MAX, d["speed"] / V_MAX * 2 - 1], axis=1).astype(np.float32)
        xs.append(x); ys.append(np.clip(y, -1, 1))
    x = np.concatenate(xs); y = np.concatenate(ys)
    # Mirror augmentation.
    x = np.concatenate([x, x[:, ::-1]]); y = np.concatenate([y, y * np.array([-1, 1], np.float32)])
    idx = np.random.permutation(len(x)); n_val = len(x) // 10
    val, tr = idx[:n_val], idx[n_val:]
    X = torch.from_numpy(np.ascontiguousarray(x)).unsqueeze(1); Y = torch.from_numpy(y)
    model = TinyLidarNet(x.shape[1])
    opt = torch.optim.Adam(model.parameters(), lr=5e-4)
    loss_fn = nn.MSELoss()
    log = []
    t0 = time.time()
    for epoch in range(25):
        model.train()
        perm = torch.from_numpy(np.random.permutation(tr))
        tot = 0.0
        for i in range(0, len(perm), 256):
            b = perm[i:i + 256]
            opt.zero_grad()
            loss = loss_fn(model(X[b]), Y[b])
            loss.backward(); opt.step()
            tot += loss.item() * len(b)
        model.eval()
        with torch.no_grad():
            vl = loss_fn(model(X[val]), Y[val]).item()
        log.append({"epoch": epoch, "train_mse": tot / len(tr), "val_mse": vl, "t_s": time.time() - t0})
        print(json.dumps(log[-1]), flush=True)
    model.eval()
    torch.onnx.export(model, (torch.zeros(1, 1, x.shape[1]),), out, dynamo=False, opset_version=17,
                      input_names=["scan"], output_names=["action"])
    with open(out + ".json", "w") as f:
        json.dump({"samples": int(len(x)), "train": int(len(tr)), "val": int(n_val), "log": log,
                   "data": meta, "torch": torch.__version__}, f, indent=1)


if __name__ == "__main__":
    main()
