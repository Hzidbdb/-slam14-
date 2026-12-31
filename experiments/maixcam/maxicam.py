"""在电脑上保存图像预处理各步骤和 A4 纸面几何叠加图。"""

import argparse
from pathlib import Path

import cv2
import numpy as np

from E import detect_paper, draw_overlay, project_circle


def preprocess(img):
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    equalized = cv2.equalizeHist(gray)
    thresh = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_MEAN_C,
                                   cv2.THRESH_BINARY, 11, 2)
    contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    edged = img.copy()
    cv2.drawContours(edged, contours, -1, (0, 255, 0), 2)
    return {"gray": gray, "equalized": equalized, "threshold": thresh, "contours": edged}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", type=Path, help="输入图片")
    parser.add_argument("--output", type=Path, required=True, help="新的结果目录")
    args = parser.parse_args()
    try:
        data = np.fromfile(args.image, dtype=np.uint8)
        img = cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None
        if img is None:
            parser.error("无法解码输入图片")
        results = preprocess(img)
        corners = detect_paper(img)
        if corners is not None:
            overlay = img.copy()
            draw_overlay(overlay, project_circle(corners))
            results["a4"] = overlay
        else:
            print("没有找到合适的凸四边形，仅保存预处理结果。")
        args.output.mkdir(parents=True, exist_ok=False)
        for name, result in results.items():
            ok, encoded = cv2.imencode(".png", result)
            if not ok:
                raise ValueError(f"无法编码 {name}.png")
            encoded.tofile(args.output / f"{name}.png")
    except (OSError, ValueError, cv2.error) as exc:
        parser.error(str(exc))
    print(f"已保存 {len(results)} 张图到 {args.output}")


if __name__ == "__main__":
    main()
