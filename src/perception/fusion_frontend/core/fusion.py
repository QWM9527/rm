"""Two LiDARs and two rectified RGB cameras. All transforms map sensor to base."""
import numpy as np


def transform(matrix):
    m = np.asarray(matrix, float)
    if (m.shape != (4, 4) or not np.isfinite(m).all()
            or not np.allclose(m[3], [0, 0, 0, 1])
            or not np.allclose(m[:3,:3].T @ m[:3,:3], np.eye(3), atol=1e-5)
            or np.linalg.det(m[:3,:3]) < 0):
        raise ValueError("Expected rigid sensor-to-base transform")
    return m


def fuse(cfg, stamps_ns, clouds, images):
    if len(stamps_ns) != 4 or len(clouds) != 2 or len(images) != 2:
        raise ValueError("Expected two clouds followed by two images")
    if max(stamps_ns)-min(stamps_ns) > cfg["slop_ms"] * 1e6:
        raise ValueError("Timestamp spread exceeds tolerance")
    parts = []
    for i, cloud in enumerate(clouds):
        m = transform(cfg["lidars"][i])
        p = np.asarray(cloud, float).reshape(-1, 3)
        p = p[np.isfinite(p).all(axis=1)]
        r = np.linalg.norm(p, axis=1)
        p = p[(r >= cfg["min_m"]) & (r <= cfg["max_m"])]
        parts.append(p @ m[:3,:3].T + m[:3,3])
    xyz = np.concatenate(parts)
    depth_maps, features = [], []
    for i, image in enumerate(images):
        cam = cfg["cameras"][i]
        w, h = cam["size"]
        if image.shape != (h, w, 3) or image.dtype != np.uint8:
            raise ValueError("Expected calibrated resolution and RGB8")
        m = transform(cam["to_base"])
        fx, fy, cx, cy = cam["intrinsics"]
        if min(fx, fy) <= 0 or not np.isfinite(cam["intrinsics"]).all():
            raise ValueError("Invalid camera intrinsics")
        p = (xyz - m[:3,3]) @ m[:3,:3]
        ids = np.flatnonzero(p[:,2] > 1e-4)
        uv = np.rint(p[ids,:2] / p[ids,2:] * [fx, fy] + [cx, cy])
        valid = ((uv >= 0) & (uv < [w,h])).all(axis=1)
        ids = ids[valid]
        u, v = uv[valid].astype(int).T
        z = p[ids,2]
        depth = np.full((h,w), np.inf)
        np.minimum.at(depth, (v,u), z)
        visible = z == depth[v,u]
        rgb = np.full((len(xyz),3), -1, dtype=np.int16)
        rgb[ids[visible]] = image[v[visible],u[visible]]
        depth[~np.isfinite(depth)] = np.nan
        depth_maps.append(depth.astype(np.float32))
        features.append(rgb)
    return np.column_stack((xyz, *features)).astype(np.float32), depth_maps
