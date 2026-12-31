"""单张 RGB 图像或已有的相对深度图 → 反投影 → PLY 点云。"""

import argparse
from pathlib import Path

import numpy as np


def backproject(depth, rgb=None, *, inverse=False, intrinsics=None,
                percentile=99, max_points=200000):
    """输入 H×W 数组和可选的 H×W×3 RGB 数组，返回 XYZ 和 RGB。"""
    depth = np.asarray(depth)
    if depth.ndim != 2 or depth.dtype.kind not in "iuf":
        raise ValueError("深度图必须是二维实数数组")
    h, w = depth.shape
    if rgb is not None:
        rgb = np.asarray(rgb)
        if rgb.shape != (h, w, 3) or rgb.dtype != np.uint8:
            raise ValueError("RGB 须为与深度图对齐的 H×W×3 uint8 数组")
    if intrinsics is None:
        fx = fy = max(h, w)              # 近似焦距
        cx, cy = w / 2.0, h / 2.0        # 光心
    else:
        fx, fy, cx, cy = intrinsics
    if not np.isfinite([fx, fy, cx, cy]).all() or fx <= 0 or fy <= 0:
        raise ValueError("内参须为有限值，焦距必须大于 0")
    if (not 0 < percentile <= 100 or not isinstance(max_points, (int, np.integer))
            or max_points < 1):
        raise ValueError("百分位须在 (0, 100] 内，点数上限须为正整数")

    # 先过滤和降采样，再计算三维坐标。等深平面也要保留。
    y, x = np.nonzero(np.isfinite(depth) & (depth > 0))
    if not x.size:
        raise ValueError("没有有限且大于 0 的深度值")
    z = depth[y, x].astype(np.float64)
    if inverse:
        with np.errstate(over="ignore"):
            z = 1.0 / z
    if not np.isfinite(z).all():
        raise ValueError("深度超出数值范围")
    cutoff = np.percentile(z, percentile, method="higher")
    idx = np.flatnonzero(z <= cutoff)
    if idx.size > max_points:
        idx = np.random.default_rng(0).choice(idx, max_points, replace=False)
    x, y, z = x[idx], y[idx], z[idx]

    # 反投影生成 3D 点云。图像向下为正，显示时翻转 Y 轴。
    with np.errstate(over="ignore"):
        x3d = (x - cx) * z / fx
        y3d = (y - cy) * z / fy
    if not (np.isfinite(x3d).all() and np.isfinite(y3d).all()):
        raise ValueError("反投影结果超出数值范围")
    points = np.column_stack((x3d, -y3d, z))
    colors = rgb[y, x] if rgb is not None else np.full(points.shape, 255, dtype=np.uint8)
    return points, colors


def write_ply(path, points, colors):
    """写 ASCII PLY，保留已有文件。"""
    if len(points) != len(colors):
        raise ValueError("点和颜色的数量不一致")
    with Path(path).open("x", encoding="ascii", newline="\n") as f:
        f.write("ply\nformat ascii 1.0\n")
        f.write(f"element vertex {len(points)}\n")
        f.write("property double x\nproperty double y\nproperty double z\n")
        f.write("property uchar red\nproperty uchar green\nproperty uchar blue\n")
        f.write("end_header\n")
        for (x, y, z), (r, g, b) in zip(points, colors):
            f.write(f"{x:.12g} {y:.12g} {z:.12g} {r} {g} {b}\n")


def estimate_depth(bgr, checkpoint, encoder):
    # 只有本地推理模式才需要这些依赖和权重。
    import torch
    from depth_anything_v2.dpt import DepthAnythingV2

    configs = {
        "vits": (64, [48, 96, 192, 384]),
        "vitb": (128, [96, 192, 384, 768]),
        "vitl": (256, [256, 512, 1024, 1024]),
    }
    features, channels = configs[encoder]
    model = DepthAnythingV2(encoder=encoder, features=features, out_channels=channels)
    model.load_state_dict(torch.load(checkpoint, map_location="cpu", weights_only=True))
    device = "cuda" if torch.cuda.is_available() else "cpu"
    return model.to(device).eval().infer_image(bgr)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--depth", type=Path, help="已有的二维 .npy 深度图")
    source.add_argument("--checkpoint", type=Path, help="本地 Depth Anything V2 权重")
    parser.add_argument("--encoder", choices=("vits", "vitb", "vitl"), default="vitb")
    parser.add_argument("--image", type=Path, help="对齐的彩色图，推理时必填")
    parser.add_argument("--output", type=Path, required=True, help="新的 PLY 文件路径")
    parser.add_argument("--kind", choices=("depth", "inverse"), help="原值作 Z 或取倒数")
    parser.add_argument("--intrinsics", nargs=4, type=float, metavar=("FX", "FY", "CX", "CY"))
    parser.add_argument("--percentile", type=float, default=99, help="保留到 Z 的第几百分位")
    parser.add_argument("--max-points", type=int, default=200000)
    args = parser.parse_args()
    if args.checkpoint and not args.image:
        parser.error("使用 --checkpoint 时还需要 --image")
    if args.checkpoint and not args.checkpoint.is_file():
        parser.error(f"找不到本地权重：{args.checkpoint}")
    if args.output.exists():
        parser.error(f"输出文件已存在，请换一个文件名：{args.output}")
    try:
        rgb = None
        if args.image:
            import cv2
            encoded = np.fromfile(args.image, dtype=np.uint8)
            bgr = cv2.imdecode(encoded, cv2.IMREAD_COLOR) if encoded.size else None
            if bgr is None:
                raise ValueError(f"无法读取图像：{args.image}")
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        if args.depth:
            depth = np.load(args.depth, allow_pickle=False)
        else:
            depth = estimate_depth(bgr, args.checkpoint, args.encoder)
        kind = args.kind or ("depth" if args.depth else "inverse")
        points, colors = backproject(depth, rgb, inverse=kind == "inverse",
                                     intrinsics=args.intrinsics, percentile=args.percentile,
                                     max_points=args.max_points)
        write_ply(args.output, points, colors)
    except (OSError, ValueError, ImportError, RuntimeError, EOFError) as exc:
        parser.error(str(exc))
    print(f"已保存 {len(points):,} 个点到 {args.output}，可用 MeshLab 查看。")


if __name__ == "__main__":
    main()
