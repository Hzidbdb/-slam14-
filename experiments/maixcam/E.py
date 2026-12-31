# 原稿节选 · A4 纸面采样与投影，略去设备初始化和取流
import math
import numpy as np
import cv2
N = 500

# A4 纠正图参数（常量，不需要每帧重算）
A4_W = 297
A4_H = 210
center_x = A4_W // 2
center_y = A4_H // 2
px_per_cm_x = A4_W / 21.0
px_per_cm_y = A4_H / 29.7
radius_px = int((px_per_cm_x + px_per_cm_y) / 2 * 6)

# 目标矩形顶点（常量）
dst_pts = np.array([
    [0, 0],
    [A4_W - 1, 0],
    [A4_W - 1, A4_H - 1],
    [0, A4_H - 1]
], dtype="float32")

# 预计算纠正图坐标系中的圆上采样点（常量，只需要算一次）
circle_points_rect = []
for i in range(N):
    theta = 2 * math.pi * i / N - math.pi / 2  # 从顶部开始逆时针
    x = center_x + radius_px * math.cos(theta)
    y = center_y + radius_px * math.sin(theta)
    circle_points_rect.append([[x, y]])
circle_points_rect = np.array(circle_points_rect, dtype=np.float32)

def line_intersection(p1, p2, p3, p4):
    A = np.array([
        [p2[0] - p1[0], p3[0] - p4[0]],
        [p2[1] - p1[1], p3[1] - p4[1]]
    ], dtype=float)
    b = np.array([p3[0] - p1[0], p3[1] - p1[1]], dtype=float)
    det = np.linalg.det(A)
    if abs(det) < 1e-6:
        return (p1 + p2 + p3 + p4) / 4.0
    t = np.linalg.solve(A, b)
    return p1 + t[0] * (p2 - p1)
