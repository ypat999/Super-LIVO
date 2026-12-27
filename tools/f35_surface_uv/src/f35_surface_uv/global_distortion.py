"""Global metre-scale Jacobian distortion metrics for an unwrapped mesh."""

from __future__ import annotations

import numpy as np


def face_jacobians(payload: dict, metre_scale: float = 1.0):
    vertices = np.asarray(payload["vertices"], float)
    faces = np.asarray(payload["faces"], np.int64)
    uv = np.asarray(payload["uv_per_loop"], float)
    face_loops = np.asarray(payload["face_loop_indices"], np.int64)
    p = vertices[faces]
    u = uv[face_loops] * metre_scale

    e1 = p[:, 1] - p[:, 0]
    length = np.linalg.norm(e1, axis=1)
    good = length > 1e-12
    t = np.divide(e1, length[:, None], out=np.zeros_like(e1), where=good[:, None])
    normal = np.cross(e1, p[:, 2] - p[:, 0])
    normal_length = np.linalg.norm(normal, axis=1)
    n = np.divide(normal, normal_length[:, None], out=np.zeros_like(normal),
                  where=(normal_length > 1e-12)[:, None])
    b = np.cross(n, t)
    B = np.empty((len(faces), 2, 2))
    d1 = p[:, 1] - p[:, 0]
    d2 = p[:, 2] - p[:, 0]
    B[:, 0, 0] = np.sum(d1 * t, axis=1)
    B[:, 0, 1] = np.sum(d2 * t, axis=1)
    B[:, 1, 0] = np.sum(d1 * b, axis=1)
    B[:, 1, 1] = np.sum(d2 * b, axis=1)
    A = np.stack([u[:, 1] - u[:, 0], u[:, 2] - u[:, 0]], axis=2)
    valid = good & (normal_length > 1e-12) & (np.abs(np.linalg.det(B)) > 1e-14)
    J = np.full((len(faces), 2, 2), np.nan)
    J[valid] = A[valid] @ np.linalg.inv(B[valid])
    return J, valid


def global_distortion(payload: dict, normalize_blender_uv: bool = True):
    faces = np.asarray(payload["faces"], np.int64)
    vertices = np.asarray(payload["vertices"], float)
    uv = np.asarray(payload["uv_per_loop"], float)
    face_loops = np.asarray(payload["face_loop_indices"], np.int64)
    p = vertices[faces]
    u = uv[face_loops]
    area3 = np.linalg.norm(np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), axis=1) / 2
    area2 = np.abs(np.cross(u[:, 1] - u[:, 0], u[:, 2] - u[:, 0])) / 2
    scale = float(np.sqrt(area3.sum() / area2.sum())) if normalize_blender_uv else 1.0
    J, valid = face_jacobians(payload, scale)
    ss = np.linalg.svd(J[valid], compute_uv=False)
    s0, s1 = ss[:, 0], np.maximum(ss[:, 1], 1e-12)
    ratio = s0 / s1
    det = np.linalg.det(J[valid])
    signed_area_ratio = det  # J maps metres to metres
    area_ratio = np.abs(signed_area_ratio)
    weights = area3[valid]

    def weighted_quantile(values, quantiles):
        order = np.argsort(values)
        v = values[order]
        w = weights[order]
        cw = (np.cumsum(w) - 0.5 * w) / max(w.sum(), 1e-30)
        return {f"p{int(q * 100)}": float(np.interp(q, cw, v)) for q in quantiles}

    signed2 = np.cross(u[:, 1] - u[:, 0], u[:, 2] - u[:, 0])
    uv_vertices = uv.reshape(-1, 2)
    spans = np.ptp(uv_vertices, axis=0) * scale
    return {
        "status": "PROVISIONAL_METRE_SCALE",
        "metre_per_uv_unit": scale,
        "uv_span_m": spans.tolist(),
        "area_3d_m2": float(area3.sum()),
        "area_uv_m2": float(area2.sum() * scale ** 2),
        "area_global_ratio": float(area2.sum() * scale ** 2 / area3.sum()),
        "flip_faces": int(np.sum(signed2 < 0)),
        "invalid_jacobian_faces": int((~valid).sum()),
        "sigma_max": weighted_quantile(s0, [0.01, 0.05, 0.5, 0.95, 0.99]),
        "sigma_min": weighted_quantile(s1, [0.01, 0.05, 0.5, 0.95, 0.99]),
        "singular_ratio": weighted_quantile(ratio, [0.5, 0.9, 0.95, 0.99]),
        "area_ratio_abs": weighted_quantile(area_ratio, [0.01, 0.05, 0.5, 0.95, 0.99]),
        "log_area_error_abs": weighted_quantile(np.abs(np.log(np.maximum(area_ratio, 1e-12))), [0.5, 0.9, 0.95, 0.99]),
        "faces_singular_ratio_gt_1p5": int(np.sum(ratio > 1.5)),
        "faces_singular_ratio_gt_2": int(np.sum(ratio > 2.0)),
        "faces_area_ratio_outside_0p8_1p25": int(np.sum((area_ratio < .8) | (area_ratio > 1.25))),
        "note": "Area-weighted Jacobian statistics; scale chosen by equal total area for normalized Blender UVs. No physical dimension claim.",
    }
