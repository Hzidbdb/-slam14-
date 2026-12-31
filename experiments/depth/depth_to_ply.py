# 学习原稿节选 · 假设 img、depth 和 OUTPUT_PLY 已指定
import numpy as np
import cv2

# ============ 4. 反投影生成 3D 点云 ============
h, w = depth.shape
fx = fy = max(h, w)          # 近似焦距
cx, cy = w / 2.0, h / 2.0    # 光心

y, x = np.mgrid[0:h, 0:w]
z = depth.astype(np.float64)
x3d = (x - cx) * z / fx
y3d = (y - cy) * z / fy

points = np.stack([x3d, -y3d, z], axis=-1).reshape(-1, 3)
colors = cv2.cvtColor(img, cv2.COLOR_BGR2RGB).reshape(-1, 3)

# 过滤 + 降采样
valid = (z.ravel() > 0) & (z.ravel() < np.percentile(z, 99))
points, colors = points[valid], colors[valid]

n = min(200000, len(points))
idx = np.random.choice(len(points), n, replace=False)
points, colors = points[idx], colors[idx]
print(f'点云点数: {len(points):,}')

# ============ 5. 写 PLY 文件 ============
with open(OUTPUT_PLY, 'w') as f:
    f.write("ply\nformat ascii 1.0\n")
    f.write(f"element vertex {len(points)}\n")
    f.write("property float x\nproperty float y\nproperty float z\n")
    f.write("property uchar red\nproperty uchar green\nproperty uchar blue\n")
    f.write("end_header\n")
    for p, c in zip(points, colors):
        f.write(f"{p[0]:.6f} {p[1]:.6f} {p[2]:.6f} {c[0]} {c[1]} {c[2]}\n")

print(f'点云已保存: {OUTPUT_PLY}')
print('用 MeshLab (https://www.meshlab.net/) 打开查看')
