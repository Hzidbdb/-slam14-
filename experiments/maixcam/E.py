"""横放 A4 纸的平面单应性演示。只有运行 preview() 才导入 MaixPy。"""

import time

import cv2
import numpy as np


N = 500                    # 圆周总采样点数
CAM_W, CAM_H = 512, 320    # 摄像头宽度、高度
DETECT_INTERVAL = 10       # 矩形检测降频间隔（每 N 帧检测一次）

# 目标矩形顶点。直接用毫米描述纸面，不用像素近似厘米。
A4_W, A4_H = 297.0, 210.0
PAPER = np.array([[0, 0], [A4_W, 0], [A4_W, A4_H], [0, A4_H]], np.float32)
CENTER = np.array([A4_W / 2, A4_H / 2], np.float32)

# 预计算纸面上的圆周采样点。图像 Y 轴向下，从顶部开始顺时针。
theta = np.arange(N) * (2 * np.pi / N) - np.pi / 2
CIRCLE = (CENTER + 60.0 * np.column_stack((np.cos(theta), np.sin(theta)))).astype(np.float32)


def order_corners(points):
    """横放、正向看纸面，返回左上、右上、右下、左下。"""
    points = np.asarray(points, dtype=np.float32)
    if points.shape != (4, 2) or not np.isfinite(points).all():
        raise ValueError("需要四个有限的二维角点")
    # 先沿凸包走一圈，避免分别取坐标和、差的极值时重复选到同一个点。
    hull = cv2.convexHull(points, clockwise=False).reshape(-1, 2)
    if len(hull) != 4 or cv2.contourArea(hull) < 1e-5:
        raise ValueError("角点不能重复、共线或位于三角形内部")
    start = min(range(4), key=lambda i: (hull[i].sum(), hull[i, 1], hull[i, 0]))
    return np.roll(hull, -start, axis=0)


def detect_paper(bgr):
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)
    edges = cv2.Canny(blurred, 50, 120)
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    dilated = cv2.dilate(edges, kernel, iterations=1)
    contours, _ = cv2.findContours(dilated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    # 最大凸四边形筛选
    best_rect = None
    max_area = 100
    for contour in contours:
        perimeter = cv2.arcLength(contour, True)
        approx = cv2.approxPolyDP(contour, 0.02 * perimeter, True)
        if len(approx) == 4 and cv2.isContourConvex(approx):
            area = cv2.contourArea(approx)
            if area > max_area:
                max_area = area
                best_rect = approx.reshape(4, 2)
    return best_rect


def project_circle(corners):
    rect = order_corners(corners)
    # 纸面 → 原图。把中心和圆周采样点一次性映射回原图坐标。
    matrix = cv2.getPerspectiveTransform(PAPER, rect)
    samples = np.vstack((CENTER, CIRCLE)).reshape(-1, 1, 2)
    projected = cv2.perspectiveTransform(samples, matrix).reshape(-1, 2)
    return rect, projected[0], projected[1:]


def draw_overlay(bgr, geometry, frame_count=0):
    """在原图上画变换后的圆，用 polylines 直接画，无需整图 warp。"""
    rect, center, circle = geometry
    rect = np.rint(rect).astype(np.int32)
    circle = np.rint(circle).astype(np.int32)
    cv2.polylines(bgr, [rect], True, (0, 255, 0), 2)
    for i, pt in enumerate(rect):
        cv2.circle(bgr, tuple(pt), 4, (255, 0, 0), -1)
        cv2.putText(bgr, f"P{i}", tuple(pt + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    cv2.circle(bgr, tuple(np.rint(center).astype(np.int32)), 5, (0, 0, 255), -1)
    cv2.polylines(bgr, [circle], True, (0, 0, 255), 2)
    cv2.circle(bgr, tuple(circle[frame_count % N]), 4, (0, 255, 0), -1)


def preview():
    from maix import app, camera, display, image

    cam = camera.Camera(CAM_W, CAM_H)
    disp = display.Display()
    prev_time = time.time()
    frame_count = 0
    geometry = None
    while not app.need_exit():
        frame = cam.read()
        bgr = image.image2cv(frame, False, False)
        # 每隔几帧重新检测一次，丢失目标时逐帧重检。
        if frame_count % DETECT_INTERVAL == 0 or geometry is None:
            corners = detect_paper(bgr)
            geometry = project_circle(corners) if corners is not None else None
        if geometry is not None:
            draw_overlay(bgr, geometry, frame_count)
        now = time.time()
        if now > prev_time:
            fps = 1.0 / (now - prev_time)
            cv2.putText(bgr, f"FPS: {fps:.1f}", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        prev_time = now
        frame_count += 1
        disp.show(image.cv2image(bgr, False, False))


if __name__ == "__main__":
    preview()
