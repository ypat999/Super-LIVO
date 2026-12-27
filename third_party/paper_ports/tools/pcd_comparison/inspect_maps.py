import hashlib
import sys
from pathlib import Path

import numpy as np
import open3d as o3d

for name in sys.argv[1:]:
    path = Path(name)
    if not path.is_file():
        print(name, "MISSING")
        continue
    cloud = o3d.io.read_point_cloud(str(path))
    xyz = np.asarray(cloud.points)
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    print({
        "path": str(path),
        "bytes": path.stat().st_size,
        "points": len(xyz),
        "bbox_min": xyz.min(axis=0).tolist() if len(xyz) else None,
        "bbox_max": xyz.max(axis=0).tolist() if len(xyz) else None,
        "sha256": digest,
    })
