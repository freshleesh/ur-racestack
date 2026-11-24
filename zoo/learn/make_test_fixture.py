"""Writes the tract-vs-PyTorch parity fixture for crates/unicorn-zoo-learn/tests: a small
seeded Scan1d CNN and MLP, their ONNX exports, and inputs/outputs from PyTorch."""
import json, os, sys
os.environ.setdefault("CUDA_VISIBLE_DEVICES", "")
import numpy as np, torch
from torch import nn
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from train_tinylidarnet import TinyLidarNet
from ppo import mlp, Export, N_OBS
out = sys.argv[1]
torch.manual_seed(42)
cnn = TinyLidarNet(1080).eval(); m = Export(mlp(N_OBS, 2)).eval()
rng = np.random.default_rng(1)
xs = rng.uniform(0, 1, (3, 1, 1080)).astype(np.float32)
xm = rng.uniform(-1, 1, (3, N_OBS)).astype(np.float32)
with torch.no_grad():
    yc = [cnn(torch.from_numpy(x[None])).numpy().ravel().tolist() for x in xs]
    ym = [m(torch.from_numpy(x[None])).numpy().ravel().tolist() for x in xm]
torch.onnx.export(cnn, (torch.zeros(1, 1, 1080),), f"{out}/cnn.onnx", dynamo=False, opset_version=17)
torch.onnx.export(m, (torch.zeros(1, N_OBS),), f"{out}/mlp.onnx", dynamo=False, opset_version=17)
json.dump({"cnn_in": xs.reshape(3, -1).tolist(), "cnn_out": yc, "mlp_in": xm.tolist(), "mlp_out": ym},
          open(f"{out}/parity.json", "w"))
