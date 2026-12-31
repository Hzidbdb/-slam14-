# 学习原稿节选 · 仅保留 NumPy 计算部分
import numpy as np

def _solve_cubic(a, b, c):
    """x^3 + a*x^2 + b*x + c = 0 → 3 real roots, descending"""
    p = b - a*a / 3.0
    q = c - a*b/3.0 + 2.0*a*a*a / 27.0
    disc = -p*p*p / 27.0
    if disc <= 0: disc = 0.0
    acos_arg = -q * 0.5 / np.sqrt(disc if disc > 1e-30 else 1e-30)
    acos_arg = np.clip(acos_arg, -1.0, 1.0)
    phi = np.arccos(acos_arg)
    r = 2.0 * np.sqrt(max(-p/3.0, 0.0))
    shift = a / 3.0
    roots = np.array([r * np.cos((phi + 2.0*np.pi*k) / 3.0) - shift for k in range(3)])
    return -np.sort(-roots)  # descending

def _mat33_symeig(A):
    """3x3 symmetric eigendecomposition: eigenvalues descending, eigenvectors in columns"""
    a11, a22, a33 = A[0,0], A[1,1], A[2,2]
    a12, a13, a23 = A[0,1], A[0,2], A[1,2]
    p = a11 + a22 + a33
    q = a11*a22 + a11*a33 + a22*a33 - a12*a12 - a13*a13 - a23*a23
    r = a11*a22*a33 + 2.0*a12*a13*a23 - a11*a23*a23 - a22*a13*a13 - a33*a12*a12
    lam = _solve_cubic(-p, q, -r)

    V = np.zeros((3, 3))
    for k in range(3):
        B = A.copy()
        B[0,0] -= lam[k]; B[1,1] -= lam[k]; B[2,2] -= lam[k]
        # cross product of two largest-magnitude rows
        rows = [B[0], B[1], B[2]]
        nrm = [np.dot(r, r) for r in rows]
        idx = np.argsort(nrm)[::-1]
        i0, i1 = idx[0], idx[1]
        v = np.cross(rows[i0], rows[i1])
        n = np.linalg.norm(v)
        if n < 1e-15: v = np.array([1.0, 0.0, 0.0])
        else: v /= n
        V[:, k] = v
    return lam, V

def _mat33_svd(A):
    """3x3 SVD: A = U @ diag(S) @ V.T"""
    AtA = A.T @ A
    lam, V = _mat33_symeig(AtA)
    S = np.sqrt(np.maximum(lam, 0))
    AV = A @ V
    U = np.zeros((3, 3))
    for j in range(3):
        if S[j] > 1e-15:
            U[:, j] = AV[:, j] / S[j]
    # fill degenerate columns
    for j in range(3):
        if S[j] < 1e-15:
            if j == 0:
                U[:, 0] = [1, 0, 0]
            elif j == 1:
                ref = np.array([0.0, 1.0, 0.0]) if abs(U[0,0]) > 0.9 else np.array([1.0, 0.0, 0.0])
                U[:, 1] = np.cross(U[:, 0], ref)
                U[:, 1] /= np.linalg.norm(U[:, 1])
            else:
                U[:, 2] = np.cross(U[:, 0], U[:, 1])
                n = np.linalg.norm(U[:, 2])
                if n < 1e-10: U[:, 2] = [1, 0, 0]
                else: U[:, 2] /= n
    return U, S, V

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

def _log_so3(R):
    """Rotation matrix → rotation vector"""
    cos_t = (R[0,0] + R[1,1] + R[2,2] - 1.0) * 0.5
    cos_t = np.clip(cos_t, -1.0, 1.0)
    theta = np.arccos(cos_t)
    if theta < 1e-10:
        return np.array([R[2,1]-R[1,2], R[0,2]-R[2,0], R[1,0]-R[0,1]]) * 0.5
    f = theta / (2.0 * np.sin(theta))
    return np.array([R[2,1]-R[1,2], R[0,2]-R[2,0], R[1,0]-R[0,1]]) * f

def pnp_solve_py(pts3D, pts2D, fx, fy, cx, cy, refine=True):
    """纯 Python EPnP 位姿求解

    Args:
        pts3D: (n,3) world coords
        pts2D: (n,2) pixel coords
        fx,fy,cx,cy: camera intrinsics
        refine: enable LM reprojection refinement
    Returns: R(3,3), t(3,), iterations, reproj_rms
    """
    n_pts = pts3D.shape[0]
    if n_pts < 4:
        return None

    # Normalize image coords
    u_n = (pts2D[:,0] - cx) / fx
    v_n = (pts2D[:,1] - cy) / fy

    # ---- Step 1: Select 4 control points (centroid + PCA) ----
    centroid = pts3D.mean(axis=0)
    centered = pts3D - centroid
    cov = centered.T @ centered / n_pts
    lam, V = _mat33_symeig(cov)

    ctrl_w = np.zeros((4, 3))
    ctrl_w[0] = centroid
    for k in range(3):
        s = np.sqrt(max(lam[k], 0.0))
        ctrl_w[k+1] = centroid + s * V[:, k]

    # Fix degeneracy: if control points too close, use cross product for 3rd direction
    c2, c3, c4 = ctrl_w[1], ctrl_w[2], ctrl_w[3]
    d23 = np.sum((c2-c3)**2); d24 = np.sum((c2-c4)**2); d34 = np.sum((c3-c4)**2)
    if min(d23,d24,d34) < 1e-10:
        v1 = c2 - centroid; v2 = c3 - centroid
        v3 = np.cross(v1, v2)
        n3 = np.linalg.norm(v3)
        if n3 > 1e-12:
            s = np.sqrt(max(lam[2], lam[0]*0.1))
            if s < 1e-10: s = np.sqrt(max(lam[0], 1.0)) * 0.1
            ctrl_w[3] = centroid + s * v3 / n3

    # ---- Step 2: Barycentric coordinates ----
    A = np.vstack([ctrl_w.T, np.ones((1, 4))])  # 4x4
    alpha = np.linalg.solve(A, np.hstack([pts3D, np.ones((n_pts,1))]).T).T  # n×4

    # ---- Step 3: Build M matrix (2n × 12) ----
    M = np.zeros((2*n_pts, 12))
    for i in range(n_pts):
        u, v = u_n[i], v_n[i]
        a = alpha[i]
        row0 = 2*i; row1 = 2*i + 1
        for j in range(4):
            c0 = j*3
            M[row0, c0:c0+3] = [a[j], 0, -u*a[j]]
            M[row1, c0:c0+3] = [0, a[j], -v*a[j]]

    # ---- Step 4: Null space of M^T M ----
    C = M.T @ M  # 12×12
    eigvals, eigvecs = np.linalg.eigh(C)
    # Take up to N=4 smallest eigenvectors
    N = min(4, np.sum(eigvals < eigvals[0]*100 + 1e-10))
    eigvecs_small = eigvecs[:, :N]  # 12×N

    # ---- Step 5: Beta optimization ----
    # Precompute world control point distances
    pairs = [(0,1),(0,2),(0,3),(1,2),(1,3),(2,3)]
    dist2_w = np.array([np.sum((ctrl_w[a]-ctrl_w[b])**2) for a,b in pairs])

    if N == 1:
        # Closed form: beta = sqrt(Σ dist2_w / Σ dist2_v)
        sv = eigvecs_small[:, 0].reshape(4, 3)
        sum_dw, sum_dv = 0.0, 0.0
        for pi, (a,b) in enumerate(pairs):
            dv2 = np.sum((sv[a]-sv[b])**2)
            if dv2 > 1e-20:
                sum_dw += dist2_w[pi]
                sum_dv += dv2
        beta = np.array([np.sqrt(sum_dw / max(sum_dv, 1e-20))])
    else:
        # N>1: simple beta = [1,0,...,0] works as initial guess
        beta = np.zeros(N); beta[0] = 1.0
        # Quick LM to satisfy distance constraints
        for _ in range(20):
            x_cam = (eigvecs_small @ beta).reshape(4, 3)
            r = np.zeros(6)
            J = np.zeros((6, N))
            for pi, (a,b) in enumerate(pairs):
                d = x_cam[a] - x_cam[b]
                d2 = np.dot(d, d)
                r[pi] = d2 - dist2_w[pi]
                for k in range(N):
                    vk_a = eigvecs_small[a*3:(a+1)*3, k]
                    vk_b = eigvecs_small[b*3:(b+1)*3, k]
                    J[pi, k] = 2.0 * np.dot(d, vk_a - vk_b)
            H = J.T @ J
            H_aug = H + np.eye(N) * 1e-6
            try:
                dx = np.linalg.solve(H_aug, -J.T @ r)
                beta += dx
                if np.linalg.norm(dx) < 1e-12:
                    break
            except np.linalg.LinAlgError:
                break

    # ---- Step 6: Recover control points in camera frame ----
    x_cam = (eigvecs_small @ beta).reshape(4, 3)
    ctrl_c = x_cam

    # ---- Step 7: Recover all 3D points in camera frame ----
    pts3D_c = alpha @ ctrl_c  # n×3

    # Sign fix: ensure Z>0 (in front of camera)
    if np.sum(pts3D_c[:, 2] < 0) > n_pts / 2:
        pts3D_c = -pts3D_c

    # ---- Step 8: Horn absolute orientation (3D-3D) ----
    cw = pts3D.mean(axis=0)
    cc = pts3D_c.mean(axis=0)
    dw = pts3D - cw
    dc = pts3D_c - cc
    H_mat = dc.T @ dw
    U, S, Vt = np.linalg.svd(H_mat)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1] *= -1
        R = Vt.T @ U.T
    t = cc - R @ cw

    # ---- Step 9: LM reprojection refinement ----
    iters = 0
    if refine:
        pose = np.hstack([_log_so3(R), t])  # [rx,ry,rz,tx,ty,tz]
        lam = -1.0  # auto-init
        nu = 2.0
        cost = 1e308
        # compute initial cost
        r_cur = np.zeros(2*n_pts)
        for i in range(n_pts):
            pc = R @ pts3D[i] + t
            inv_z = 1.0 / max(abs(pc[2]), 1e-10)
            r_cur[2*i]   = fx*pc[0]*inv_z + cx - pts2D[i,0]
            r_cur[2*i+1] = fy*pc[1]*inv_z + cy - pts2D[i,1]
        cost = 0.5 * np.dot(r_cur, r_cur)

        for iters in range(30):
            # Numerical Jacobian
            J = np.zeros((2*n_pts, 6))
            for j in range(6):
                h = 1.49e-8 * max(abs(pose[j]), 1.0)
                saved = pose[j]
                pose[j] = saved + h
                # Project with perturbed pose
                R_pert = _rodrigues(pose[:3])
                t_pert = pose[3:6]
                for i in range(n_pts):
                    pc = R_pert @ pts3D[i] + t_pert
                    inv_z = 1.0 / max(abs(pc[2]), 1e-10)
                    J[2*i, j]   = (fx*pc[0]*inv_z + cx - pts2D[i,0] - r_cur[2*i]) / h
                    J[2*i+1, j] = (fy*pc[1]*inv_z + cy - pts2D[i,1] - r_cur[2*i+1]) / h
                pose[j] = saved

            H = J.T @ J
            g = J.T @ r_cur

            # Gradient convergence check
            if np.max(np.abs(g)) < 1e-10:
                break

            # Auto lambda
            if lam < 0:
                lam = 1e-3 * max(np.diag(H))

            # Solve with damping
            for _ in range(20):
                H_aug = H + lam * np.eye(6)
                try:
                    L = np.linalg.cholesky(H_aug)
                    dx = np.linalg.solve(L.T, np.linalg.solve(L, -g))
                except np.linalg.LinAlgError:
                    lam *= nu; nu *= 2.0
                    continue

                pose_trial = pose + dx
                R_trial = _rodrigues(pose_trial[:3])
                t_trial = pose_trial[3:6]
                r_trial = np.zeros(2*n_pts)
                for i in range(n_pts):
                    pc = R_trial @ pts3D[i] + t_trial
                    inv_z = 1.0 / max(abs(pc[2]), 1e-10)
                    r_trial[2*i]   = fx*pc[0]*inv_z + cx - pts2D[i,0]
                    r_trial[2*i+1] = fy*pc[1]*inv_z + cy - pts2D[i,1]
                cost_trial = 0.5 * np.dot(r_trial, r_trial)

                # NaN guard
                if cost_trial != cost_trial:
                    lam *= nu; nu *= 2.0; continue

                pred = 0.5 * dx @ (lam*dx - g)
                rho = (cost - cost_trial) / max(abs(pred), 1e-30)

                if rho > 0 or cost_trial < cost:
                    pose = pose_trial
                    r_cur = r_trial
                    cost = cost_trial
                    # Nielsen update
                    rho_cub = 2.0*rho - 1.0
                    lam *= max(1/3, 1.0 - rho_cub**3)
                    nu = 2.0
                    break
                else:
                    lam *= nu; nu *= 2.0

            # Step convergence
            if np.sqrt(np.dot(dx, dx)) < 1e-10 * (np.sqrt(np.dot(pose, pose)) + 1e-10):
                break
            if abs(pred) < 1e-15:
                break

        R = _rodrigues(pose[:3])
        t = pose[3:6]

    reproj_rms = np.sqrt(2.0 * cost / n_pts)
    return R, t, iters, reproj_rms
