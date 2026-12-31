"""从实时 PnP 原稿提取的离线求解器，坐标约定为 Pc = R @ Pw + t。"""

from itertools import combinations

import numpy as np


def _rodrigues(w):
    """Rotation vector → rotation matrix"""
    theta2 = np.dot(w, w)
    if theta2 < 1e-20:
        return np.eye(3) + np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    theta = np.sqrt(theta2)
    k = w / theta
    s, c = np.sin(theta), np.cos(theta)
    t = 1.0 - c
    kx, ky, kz = k
    return np.array([
        [c+t*kx*kx,   t*kx*ky-s*kz, t*kx*kz+s*ky],
        [t*kx*ky+s*kz, c+t*ky*ky,    t*ky*kz-s*kx],
        [t*kx*kz-s*ky, t*ky*kz+s*kx, c+t*kz*kz  ]
    ])


def make_checkerboard(rows, cols, square_mm):
    pts = np.zeros((rows * cols, 3), dtype=np.float64)
    for r in range(rows):
        for c in range(cols):
            pts[r*cols + c] = [c * square_mm, r * square_mm, 0.0]
    return pts


def _control_points(world):
    # 1. 质心 + PCA 主轴。直接分解去中心化的坐标，避免重根时叉积为零。
    centroid = world.mean(axis=0)
    centered = world - centroid
    _, s, axes = np.linalg.svd(centered, full_matrices=False)
    dim = np.count_nonzero(s > s[0] * 1e-10)
    if dim < 2:  # 重合或共线
        return None, None
    scales = s[:dim] / np.sqrt(len(world))
    ctrl = np.vstack([centroid, centroid + scales[:, None] * axes[:dim]])

    # 2. 重心坐标。平面上用三个控制点，空间中用四个，均满足 world = alpha @ ctrl。
    weights = (centered @ axes[:dim].T) / scales
    alpha = np.column_stack([1 - weights.sum(axis=1), weights])
    return ctrl, alpha


def _camera_controls(ctrl, alpha, uv):
    # 3. 逐点写出 X-uZ=0 和 Y-vZ=0，构造 2n × 3k 的矩阵 M。
    n, k = alpha.shape
    M = np.zeros((2*n, 3*k))
    M[0::2, 0::3] = alpha
    M[1::2, 1::3] = alpha
    M[0::2, 2::3] = -uv[:, :1] * alpha
    M[1::2, 2::3] = -uv[:, 1:] * alpha

    # 4. 用 M 的最小右奇异向量取代对 MᵀM 的特征分解。
    _, s, Vt = np.linalg.svd(M, full_matrices=2*n < 3*k)
    if np.count_nonzero(s > s[0] * 1e-12) < min(2*n, 3*k-1):
        return
    N = max(1, 3*k - 2*n)
    basis = Vt[-N:].reshape(N, k, 3)

    # 5. 世界系与相机系的控制点距离不变。单一零空间方向只需求尺度。
    a, b = np.array(list(combinations(range(k), 2))).T
    dist2_w = np.sum((ctrl[a] - ctrl[b])**2, axis=1)
    diff = basis[:, a] - basis[:, b]
    starts = list(np.eye(N))
    if N > 1:
        # 远处目标各控制点的深度相近，把等深猜测投影到零空间。
        starts.append(basis.sum(axis=1) @ np.r_[uv.mean(axis=0), 1.0])
    for beta in starts:
        denom = np.sum(np.einsum("i,ijk->jk", beta, diff)**2)
        if denom < 1e-20:
            continue
        beta *= np.sqrt(dist2_w.sum() / denom)
        # 只有四、五个非共面点时，按原稿的距离约束迭代，从各基向量分别试起。
        if N > 1:
            for _ in range(30):
                d = np.einsum("i,ijk->jk", beta, diff)
                r = np.sum(d*d, axis=1) - dist2_w
                J = 2 * np.einsum("jk,ijk->ji", d, diff)
                H = J.T @ J
                dx = np.linalg.solve(H + 1e-6 * H.trace() * np.eye(N), -J.T @ r)
                beta += dx
                if np.linalg.norm(dx) < 1e-12:
                    break

        # 6. 恢复相机系下的控制点。
        yield np.einsum("i,ijk->jk", beta, basis)


def _fit_pose(world, camera):
    # 7. 整体符号由深度确定。
    if np.median(camera[:, 2]) < 0:
        camera = -camera

    # 8. 绝对定向。协方差的顺序决定了旋转的方向。
    cw, cc = world.mean(axis=0), camera.mean(axis=0)
    H = (camera - cc).T @ (world - cw)
    U, _, Vt = np.linalg.svd(H)
    if np.linalg.det(U @ Vt) < 0:
        U[:, -1] *= -1
    R = U @ Vt
    return R, cc - R @ cw


def _refine(R, t, residual, r):
    # 9. LM 最小化像素残差。用小旋转左乘，避免在 π 附近取旋转对数。
    damping, nu = None, 2.0
    for iteration in range(1, 31):
        J = np.empty((len(r), 6))
        for j in range(6):
            h = 1e-7 * (1 if j < 3 else np.linalg.norm(t) + 1e-6)
            step = np.zeros(6)
            step[j] = h
            perturbed = residual(_rodrigues(step[:3]) @ R, t + step[3:])
            if perturbed is None:
                return R, t, iteration, r
            J[:, j] = (perturbed - r) / h

        H, g = J.T @ J, J.T @ r
        if np.max(np.abs(g)) < 1e-10:
            break
        if damping is None:
            damping = 1e-3 * np.max(np.diag(H))
        for _ in range(20):
            dx = np.linalg.solve(H + damping * np.eye(6), -g)
            trial_R, trial_t = _rodrigues(dx[:3]) @ R, t + dx[3:]
            trial = residual(trial_R, trial_t)
            if trial is not None and trial @ trial < r @ r:
                pred = dx @ (damping * dx - g)
                rho = (r @ r - trial @ trial) / max(pred, 1e-30)
                damping *= max(1/3, 1 - (2*rho - 1)**3)  # Nielsen 阻尼更新
                nu = 2.0
                R, t, r = trial_R, trial_t, trial
                break
            damping *= nu
            nu *= 2
        else:
            break
        if np.linalg.norm(dx) < 1e-10 or pred < 1e-15:
            break
    return R, t, iteration, r


def pnp_solve_py(pts3D, pts2D, fx, fy, cx, cy, refine=True):
    """输入世界坐标 (n,3) 和对应像素 (n,2)，返回 R, t, 迭代次数, 像素 RMS。

    点数不足、几何退化或没有正深度解时返回 None。
    """
    world, pixels = np.asarray(pts3D, float), np.asarray(pts2D, float)
    if world.ndim != 2 or world.shape[1] != 3 or pixels.shape != (len(world), 2):
        raise ValueError("需要一一对应的 (n,3) 世界点和 (n,2) 像素点")
    if not np.isfinite(world).all() or not np.isfinite(pixels).all():
        raise ValueError("点坐标必须为有限数")
    if not np.isfinite([fx, fy, cx, cy]).all() or fx <= 0 or fy <= 0:
        raise ValueError("相机内参必须为有限数，焦距必须为正")
    if len(world) < 4:
        return None
    uv = (pixels - [cx, cy]) / [fx, fy]
    ctrl, alpha = _control_points(world)
    if ctrl is None or np.linalg.matrix_rank(uv - uv.mean(axis=0)) < 2:
        return None

    def residual(R, t):
        camera = world @ R.T + t
        if np.any(camera[:, 2] <= 0):
            return None
        projected = camera[:, :2] / camera[:, 2:] * [fx, fy] + [cx, cy]
        return (projected - pixels).ravel()

    best = None
    for ctrl_c in _camera_controls(ctrl, alpha, uv):
        R, t = _fit_pose(world, alpha @ ctrl_c)
        r = residual(R, t)
        if r is None:
            continue
        iterations = 0
        if refine:
            R, t, iterations, r = _refine(R, t, residual, r)
        rms = np.sqrt((r @ r) / len(world))
        if best is None or rms < best[-1]:
            best = R, t, iterations, rms
    return best
