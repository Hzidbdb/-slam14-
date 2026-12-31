"""用合成四边形测试几何和 PC 入口，无需摄像头。"""

from itertools import permutations
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import cv2
import numpy as np

from E import detect_paper, order_corners, project_circle


class PaperTest(unittest.TestCase):
    def test_corner_order(self):
        for rect in ([[40, 20], [380, 60], [340, 280], [20, 250]],
                     [[100, 0], [200, 100], [100, 200], [0, 100]]):
            for shuffled in permutations(rect):
                np.testing.assert_array_equal(order_corners(shuffled), rect)

    def test_bad_corners(self):
        for pt in ([0, 0], [1, 0], [0.5, 0.5], [np.nan, 2]):
            with self.assertRaises(ValueError):
                order_corners([[0, 0], [2, 0], [0, 2], pt])

    def test_radius_in_millimetres(self):
        rect = np.float32([[45, 20], [350, 55], [395, 280], [20, 290]])
        _, center, circle = project_circle(rect[::-1])
        paper = np.float32([[0, 0], [297, 0], [297, 210], [0, 210]])
        transform = cv2.getPerspectiveTransform(rect, paper)
        pts = np.vstack((center, circle)).reshape(-1, 1, 2)
        recovered = cv2.perspectiveTransform(pts, transform).reshape(-1, 2)
        np.testing.assert_allclose(recovered[0], [148.5, 105], atol=1e-4)
        np.testing.assert_allclose(recovered[1], [148.5, 45], atol=1e-4)
        radii = np.linalg.norm(recovered[1:] - recovered[0], axis=1)
        np.testing.assert_allclose(radii, 60, atol=1e-4)

    def test_headless_cli(self):
        frame = np.zeros((320, 512, 3), dtype=np.uint8)
        self.assertIsNone(detect_paper(frame))
        cv2.rectangle(frame, (100, 50), (397, 260), (255, 255, 255), -1)
        script = Path(__file__).with_name("maxicam.py").resolve()
        with tempfile.TemporaryDirectory(dir=script.parent) as tmp:
            cv2.imencode(".png", frame)[1].tofile(Path(tmp) / "input.png")
            subprocess.run([sys.executable, "-B", str(script), "input.png", "--output", "out"],
                           cwd=tmp, check=True, capture_output=True)
            for name in ("gray", "equalized", "threshold", "contours", "a4"):
                raw = np.fromfile(Path(tmp) / "out" / f"{name}.png", dtype=np.uint8)
                self.assertEqual(cv2.imdecode(raw, cv2.IMREAD_COLOR).shape, frame.shape)


if __name__ == "__main__":
    unittest.main()
