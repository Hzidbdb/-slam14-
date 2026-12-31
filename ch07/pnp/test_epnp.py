"""用已知位姿生成像素，整个测试不读取照片。"""

import unittest

import numpy as np

from epnp import make_checkerboard, pnp_solve_py


K = (620.0, 630.0, 320.0, 240.0)
# 先绕 X，再绕 Z。刻意不用求解器里的旋转函数生成真值。
R = np.array([[0.8, -0.48, 0.36], [0.6, 0.64, -0.48], [0.0, 0.6, 0.8]])
t = np.array([-80.0, -60.0, 740.0])


def project(world):
    x, y, z = R @ world.T + t[:, None]
    return np.column_stack([K[0]*x/z + K[2], K[1]*y/z + K[3]])


class PoseTest(unittest.TestCase):
    def check_pose(self, world, refine):
        pose = pnp_solve_py(world, project(world), *K, refine=refine)
        self.assertIsNotNone(pose)
        rotation, translation, iterations, rms = pose
        np.testing.assert_allclose(rotation, R, atol=1e-7, rtol=0)
        np.testing.assert_allclose(translation, t, atol=1e-5, rtol=0)
        self.assertAlmostEqual(np.linalg.det(rotation), 1.0)
        self.assertLess(rms, 1e-6)
        if not refine:
            self.assertEqual(iterations, 0)

    def test_without_lm(self):
        # 正方体的 PCA 有重特征值。关闭 LM 后也应给出正确方向和误差。
        cube = np.indices((2, 2, 2)).reshape(3, -1).T * 80
        self.check_pose(cube, False)

    def test_planar(self):
        board = make_checkerboard(7, 10, 25)
        self.check_pose(board, False)
        self.check_pose(board, True)
        self.check_pose(board @ R + [40, 25, 10], True)
        self.check_pose(make_checkerboard(2, 2, 25), False)

    def test_small_set(self):
        world = np.random.default_rng(7).normal(size=(5, 3)) * 50
        for n in (4, 5):
            with self.subTest(n=n):
                self.check_pose(world[:n], True)

    def test_noisy(self):
        rng = np.random.default_rng(42)
        world = rng.normal(size=(24, 3)) * 50
        pixels = project(world) + rng.normal(0, 0.3, size=(24, 2))
        initial = pnp_solve_py(world, pixels, *K, refine=False)
        rotation, translation, iterations, rms = pnp_solve_py(world, pixels, *K)
        print(f"24 points, noise 0.3 px: RMS {initial[-1]:.4f} -> {rms:.4f} px")
        self.assertGreater(iterations, 0)
        self.assertLess(rms, initial[-1])
        self.assertLess(rms, 0.6)
        self.assertLess(np.linalg.norm(translation - t), 5.0)
        self.assertLess(np.linalg.norm(rotation - R), 0.02)

    def test_degenerate(self):
        line = np.arange(18).reshape(6, 3)
        self.assertIsNone(pnp_solve_py(line, project(line), *K))
        board = make_checkerboard(2, 3, 25)
        self.assertIsNone(pnp_solve_py(board[:3], project(board[:3]), *K))
        self.assertIsNone(pnp_solve_py(board, np.zeros((6, 2)), *K))
        with self.assertRaises(ValueError):
            pnp_solve_py(board, project(board), 0, *K[1:])


if __name__ == "__main__":
    unittest.main(verbosity=2)
