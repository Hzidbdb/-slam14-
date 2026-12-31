"""只用合成数组，不读取照片或模型。"""

from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np

from depth_to_ply import backproject, write_ply


class ProjectionTest(unittest.TestCase):
    def test_flat_plane_and_vertical_flip(self):
        points, colors = backproject([[2, 2], [2, 2]])
        np.testing.assert_allclose(points, [[-1, 1, 2], [0, 1, 2], [-1, 0, 2], [0, 0, 2]])
        self.assertTrue((colors == 255).all())

    def test_inverse_and_colors(self):
        depth = [[np.nan, 2, 0], [4, np.inf, -1]]
        rgb = np.arange(18, dtype=np.uint8).reshape(2, 3, 3)
        points, colors = backproject(depth, rgb, inverse=True, intrinsics=(2, 4, 0, 0))
        np.testing.assert_allclose(points, [[0.25, 0, 0.5], [0, -0.0625, 0.25]])
        np.testing.assert_array_equal(colors, [[3, 4, 5], [9, 10, 11]])

    def test_filter_and_sample(self):
        depth = np.arange(1, 102).reshape(1, 101)
        rgb = np.repeat(depth[..., None], 3, axis=2).astype(np.uint8)
        points, _ = backproject(depth)
        self.assertEqual(len(points), 100)
        points, colors = backproject(depth, rgb, max_points=10)
        self.assertEqual(len(points), 10)
        np.testing.assert_array_equal(points[:, 2], colors[:, 0])
        np.testing.assert_array_equal(points, backproject(depth, max_points=10)[0])

    def test_bad_input(self):
        for depth in ([1, 2], [[np.nan, 0, -1]], [["text"]]):
            with self.assertRaises(ValueError):
                backproject(depth)
        for kwargs in (dict(intrinsics=(0, 1, 0, 0)), dict(max_points=0),
                       dict(percentile=101), dict(rgb=np.zeros((2, 1, 3), dtype=np.uint8))):
            with self.assertRaises(ValueError):
                backproject([[1]], **kwargs)

    def test_npy_cli_and_no_overwrite(self):
        script = Path(__file__).with_name("depth_to_ply.py").resolve()
        with tempfile.TemporaryDirectory(dir=script.parent) as folder:
            np.save(Path(folder) / "plane.npy", [[2, 2]])
            subprocess.run([sys.executable, str(script), "--depth", "plane.npy",
                            "--output", "plane.ply"], cwd=folder, check=True, capture_output=True)
            path = Path(folder) / "plane.ply"
            header, data = path.read_text("ascii").split("end_header\n")
            self.assertIn("element vertex 2\n", header)
            self.assertEqual(data.splitlines(), ["-1 0.5 2 255 255 255", "0 0.5 2 255 255 255"])
            with self.assertRaises(FileExistsError):
                write_ply(path, [], [])


if __name__ == "__main__":
    unittest.main()
