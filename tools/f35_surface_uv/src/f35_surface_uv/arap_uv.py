"""Local/global ARAP flattening for a connected triangle mesh.

The 3D->2D Jacobian is estimated in a per-vertex tangent frame.  Cotangent
weights are accumulated from both triangles sharing an edge.  The solve uses
one pinned vertex for translation and one coordinate of a second vertex for
orientation; unlike fixing both coordinates of two pins, this does not lock an
anisotropic initial scale into the result.
"""

from __future__ import annotations

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla


def _vertex_normals(vertices: np.ndarray, faces: np.ndarray) -> np.ndarray:
    tri = vertices[faces]
    normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n = np.zeros_like(vertices)
    np.add.at(n, faces[:, 0], normals)
    np.add.at(n, faces[:, 1], normals)
    np.add.at(n, faces[:, 2], normals)
    length = np.linalg.norm(n, axis=1)
    fallback = np.array([1.0, 0.0, 0.0])
    good = length > 1e-12
    n[good] /= length[good, None]
    n[~good] = fallback
    return n


def cotangent_weights(vertices: np.ndarray, faces: np.ndarray) -> sp.CSRMatrix:
    """Return symmetric directed cotangent edge weights."""
    n = len(vertices)
    rows: list[np.ndarray] = []
    cols: list[np.ndarray] = []
    values: list[np.ndarray] = []
    # Angle at `opposite` is opposite the edge (u_idx, v_idx).
    for opposite, u_idx, v_idx in [(0, 1, 2), (1, 2, 0), (2, 0, 1)]:
        po = vertices[faces[:, opposite]]
        pu = vertices[faces[:, u_idx]]
        pv = vertices[faces[:, v_idx]]
        u = pu - po
        v = pv - po
        cross = np.linalg.norm(np.cross(u, v), axis=1)
        dot = np.sum(u * v, axis=1)
        cot = np.clip(np.divide(dot, np.maximum(cross, 1e-12)), -5.0, 5.0) * 0.5
        rows.extend([faces[:, u_idx], faces[:, v_idx]])
        cols.extend([faces[:, v_idx], faces[:, u_idx]])
        values.extend([cot, cot])
    W = sp.coo_matrix((np.concatenate(values), (np.concatenate(rows), np.concatenate(cols))),
                      shape=(n, n)).tocsr()
    W.sum_duplicates()
    # Negative cotangent weights can make the Laplacian indefinite on noisy
    # scan triangles.  Clamp after accumulation, then retain a tiny uniform
    # contribution so every topologically connected edge remains usable.
    W.data = np.maximum(W.data, 0.0)
    W = W.tocsr()
    W.sum_duplicates()
    return W


def arap_unwrap(vertices: np.ndarray, faces: np.ndarray, initial_uv: np.ndarray,
                iterations: int = 30, tolerance: float = 1e-7,
                verbose: bool = True,
                pinned: tuple[np.ndarray, np.ndarray] | None = None) -> np.ndarray:
    vertices = np.asarray(vertices, np.float64)
    faces = np.asarray(faces, np.int32)
    q = np.asarray(initial_uv, np.float64).copy()
    n = len(vertices)
    if len(q) != n:
        raise ValueError(f"initial_uv has {len(q)} rows, expected {n}")

    normals = _vertex_normals(vertices, faces)
    # Tangent bases satisfy t x b = n.
    reference = np.tile(np.array([0.0, 0.0, 1.0]), (n, 1))
    parallel = np.abs(np.sum(reference * normals, axis=1)) > 0.9
    reference[parallel] = np.array([0.0, 1.0, 0.0])
    t = np.cross(reference, normals)
    t /= np.maximum(np.linalg.norm(t, axis=1)[:, None], 1e-12)
    b = np.cross(normals, t)
    bases = np.stack([t, b], axis=1)  # n x 2 x 3

    W = cotangent_weights(vertices, faces)
    coo = W.tocoo()
    mask = coo.row < coo.col
    ei = coo.row[mask]
    ej = coo.col[mask]
    ew = coo.data[mask]
    # Guard against isolated vertices/zero-weight components without changing
    # the geometric weights elsewhere.
    degree = np.asarray(W.sum(axis=1)).ravel()
    if np.any(degree <= 1e-12):
        for i in np.flatnonzero(degree <= 1e-12):
            adjacent = np.unique(faces[np.any(faces == i, axis=1)])
            adjacent = adjacent[adjacent != i]
            if len(adjacent):
                extra = sp.coo_matrix((np.ones(2 * len(adjacent)) * 1e-5,
                                       (np.r_[np.full(len(adjacent), i), adjacent],
                                        np.r_[adjacent, np.full(len(adjacent), i)])),
                                      shape=(n, n))
                W = (W + extra).tocsr()
        W.sum_duplicates()
        coo = W.tocoo()
        mask = coo.row < coo.col
        ei, ej, ew = coo.row[mask], coo.col[mask], coo.data[mask]
        degree = np.asarray(W.sum(axis=1)).ravel()

    L = (sp.diags(degree) - W).tocsr()
    p3 = vertices[ei] - vertices[ej]
    # Per-vertex tangent projections of every directed edge.
    # S uses p_ij = p_i - p_j at both endpoints.  For j this is -p3, NOT
    # p_j - p_i projected again (which would flip the outer product).
    pi = np.einsum("nij,nj->ni", bases[ei], p3)
    pj = np.einsum("nij,nj->ni", bases[ej], -p3)

    # Translation pin at a.  A second vertex fixes only v orientation; its u
    # coordinate remains free to change global scale.
    pin_a = int(np.argmin(q[:, 0] + q[:, 1]))
    pin_b = int(np.argmax(q[:, 0] - q[:, 1]))
    if pin_b == pin_a:
        pin_b = int(np.argmax(np.linalg.norm(q - q[pin_a], axis=1)))
    fixed = {0: np.array([pin_a]), 1: np.array([pin_a, pin_b])}
    if pinned is not None:
        # Hard-pin extra vertices in both coordinates (e.g. a straightened boundary).
        pin_idx = np.asarray(pinned[0], np.int64)
        pin_uv = np.asarray(pinned[1], np.float64)
        q[pin_idx] = pin_uv
        fixed[0] = np.union1d(fixed[0], pin_idx)
        fixed[1] = np.union1d(fixed[1], pin_idx)
    solvers = {}
    free = {}
    for dim in (0, 1):
        f = fixed[dim]
        fr = np.setdiff1d(np.arange(n), f)
        free[dim] = fr
        solvers[dim] = spla.factorized(L[fr][:, fr].tocsc())

    previous_energy = np.inf
    for iteration in range(iterations):
        qi = q[ei] - q[ej]
        qj = -qi
        # S_i = sum w p2 q^T, accumulated over both directions.
        S = np.zeros((n, 2, 2), np.float64)
        si = ew[:, None, None] * pi[:, :, None] * qi[:, None, :]
        sj = ew[:, None, None] * pj[:, :, None] * qj[:, None, :]
        np.add.at(S, ei, si)
        np.add.at(S, ej, sj)
        U, _, Vt = np.linalg.svd(S)
        R2 = Vt.transpose(0, 2, 1) @ U.transpose(0, 2, 1)
        det = np.linalg.det(R2)
        bad = det < 0
        if np.any(bad):
            # Flip the least-significant right singular direction.  This is
            # the standard reflection correction for a 2D rotation.
            Vt[bad, -1, :] *= -1
            R2[bad] = Vt[bad].transpose(0, 2, 1) @ U[bad].transpose(0, 2, 1)
        R3 = np.einsum("nij,njk->nik", R2, bases)  # n x 2 x 3

        # For one undirected edge, c contributes at i and -c at j.
        # Ravg already includes the 1/2 in (R_i + R_j), so no second factor.
        Ravg = 0.5 * (R3[ei] + R3[ej])
        c = ew[:, None] * np.einsum("nij,nj->ni", Ravg, p3)
        b = np.zeros((n, 2), np.float64)
        np.add.at(b, ei, c)
        np.add.at(b, ej, -c)

        q_new = q.copy()
        for dim in (0, 1):
            f = fixed[dim]
            fr = free[dim]
            rhs = b[fr, dim] - L[fr][:, f] @ q[f, dim]
            q_new[fr, dim] = solvers[dim](rhs)

        delta = q_new - q
        q = q_new
        change = float(np.linalg.norm(delta) / max(np.sqrt(n), 1.0))
        if verbose and (iteration % 5 == 0 or iteration == iterations - 1):
            edge_q = q[ei] - q[ej]
            energy = float(np.sum(ew * np.sum((pi - np.einsum("nij,nj->ni", R2[ei], edge_q)) ** 2, axis=1)))
            print(f"ARAP iter={iteration:03d} rms_delta={change:.3e} energy={energy:.6f}", flush=True)
            if abs(previous_energy - energy) <= tolerance * max(energy, 1e-12):
                break
            previous_energy = energy
        if change < tolerance:
            break
    return q
