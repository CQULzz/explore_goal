"""对 HT_Explo 已核对的八方向权重做离线平面响应检查。

默认从当前工作区的 8dNav 读取模型，亦可传入其他 HT_Explo 检出目录。
只依赖 NumPy 和标准库。--torch-check 可在原项目 PyTorch 环境中做交叉检查。
输出到标准输出，可重定向到 CSV。不连接 ROS、仿真器或车辆。

条件为无噪声、无缺测的平面，地图分辨率 0.04 m，坡面沿 +X 升高。
0° 指 +X，180° 指 -X。所有列均为网络分类分数，不能解释为实车通行率。
"""
import argparse
import csv
import hashlib
import io
import os
from pathlib import Path
import pickle
import sys
from collections import OrderedDict
from zipfile import ZipFile

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import numpy as np

WEIGHT_SHA256 = "0a79b865d012aa633fbb9913fc4031908dfe188ec9e161ef5a3fbb34a3f8c4d4"


def array_from_storage(storage, offset, shape, stride, *_):
    if offset != 0 or storage.size != np.prod(shape):
        raise ValueError("Unexpected storage layout")
    arr = storage.reshape(shape)
    if tuple(i // arr.itemsize for i in arr.strides) != stride:
        raise ValueError("Unexpected tensor strides")
    return arr


class ArrayReader(pickle.Unpickler):
    """Only read contiguous arrays and ordered mappings from the known checkpoint."""

    def __init__(self, archive, prefix):
        super().__init__(io.BytesIO(archive.read(prefix + "/data.pkl")))
        self.archive, self.prefix = archive, prefix

    def find_class(self, module, key):
        return {("torch", "FloatStorage"): "<f4",
                ("torch", "LongStorage"): "<i8",
                ("torch._utils", "_rebuild_tensor_v2"): array_from_storage,
                ("collections", "OrderedDict"): OrderedDict}[(module, key)]

    def persistent_load(self, record):
        kind, dtype, key, _, size = record
        if kind != "storage" or not key.isnumeric() or dtype not in ("<f4", "<i8"):
            raise ValueError("Unsupported array record")
        return np.frombuffer(self.archive.read(self.prefix + "/data/" + key), dtype, count=size)


def read_arrays(file):
    data = file.read_bytes()
    if hashlib.sha256(data).hexdigest() != WEIGHT_SHA256:
        raise ValueError("This offline check only supports the verified Scout checkpoint.")
    with ZipFile(io.BytesIO(data)) as archive:
        prefix = archive.namelist()[0].split("/")[0]
        return ArrayReader(archive, prefix).load()


def numpy_scores(heights, weights):
    # Layer ordering, crop and normalization match tools/ht_cupy_bridge/model.py.
    def conv(h, layer, dilation=1):
        kernel = weights[layer + ".weight"]
        window = 1 + (kernel.shape[-1] - 1) * dilation
        patches = np.lib.stride_tricks.sliding_window_view(
            h, (window, window), axis=(2, 3)
        )[:, :, :, :, ::dilation, ::dilation]
        n, channels, rows, cols, y, x = patches.shape
        patches = patches.transpose(0, 2, 3, 1, 4, 5).reshape(n*rows*cols, channels*y*x)
        out = patches @ kernel.reshape(len(kernel), -1).T
        if layer + ".bias" in weights:
            out += weights[layer + ".bias"]
        return out.reshape(n, rows, cols, -1).transpose(0, 3, 1, 2)

    def bn(x, layer):
        def param(key):
            return weights[layer + "." + key][None, :, None, None]
        return ((x - param("running_mean")) / np.sqrt(param("running_var") + 1e-5)
                * param("weight") + param("bias"))

    h = conv(heights, "conv_grad") / 0.115837
    for i in range(1, 7):
        h = np.maximum(bn(conv(h, f"res_conv{i}"), f"res_bn{i}"), 0)
        b = f"res_block{i}."
        out = np.maximum(bn(conv(h, b + "conv1"), b + "bn1"), 0)
        h = np.maximum(bn(conv(out, b + "conv2"), b + "bn2") + h[:, :, 2:-2, 2:-2], 0)
    for i in range(1, 4):
        h = np.maximum(bn(conv(h, f"hdc_conv{i}", i), f"hdc_bn{i}"), 0)
    logits = conv(h, "conv_dim").reshape(len(heights), 8, 2)
    return 1 / (1 + np.exp(logits[:, :, 0] - logits[:, :, 1]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repo", nargs="?", type=Path, default=Path(__file__).resolve().parents[2] / "8dNav")
    parser.add_argument("--torch-check", action="store_true", help="Compare with the trusted local HT_Explo model.py and PyTorch")
    args = parser.parse_args()
    model_dir = args.repo.resolve() / "tools" / "ht_cupy_bridge"
    checkpoint = model_dir / "student_best_epoch_weights.pth"
    weights = read_arrays(checkpoint)
    # 51 x 51 是该网络的感受野。行号减小对应地图 +X 方向。
    x = np.broadcast_to((25 - np.arange(51))[:, None] * 0.04, (51, 51))
    angles = np.arange(-35, 36, 5)
    patches = np.stack([x * np.tan(np.deg2rad(a)) for a in angles]).astype("float32")[:, None]
    scores = numpy_scores(patches, weights)
    if args.torch_check:
        import torch
        sys.path.insert(0, str(model_dir))
        from model import load_student_model
        model = load_student_model(str(checkpoint), torch.device("cpu"))
        with torch.inference_mode():
            ref = model(torch.from_numpy(patches)).softmax(dim=2)[:, :, 1, 0, 0].numpy()
        np.testing.assert_allclose(scores, ref, atol=1e-4, rtol=1e-4)
        print("PyTorch comparison passed.", file=sys.stderr)
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(["gradient_along_plus_X_deg"] + [f"HT_yaw_{k*45}_deg" for k in range(8)])
    for angle, channels in zip(angles, scores):
        writer.writerow([angle] + [f"{s:.7f}" for s in channels])


if __name__ == "__main__":
    main()
