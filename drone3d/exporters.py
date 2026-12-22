"""Export point clouds to PLY and a simple OBJ mesh (Delaunay on XY)."""
import numpy as np
import cv2


def write_ply(points, colors, path):
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    colors = np.asarray(colors, dtype=np.uint8).reshape(-1, 3)
    if len(colors) != len(points):
        colors = np.tile(np.array([[40, 180, 255]], dtype=np.uint8), (len(points), 1))
    with open(path, "w") as f:
        f.write("ply\nformat ascii 1.0\n")
        f.write(f"element vertex {len(points)}\n")
        f.write("property float x\nproperty float y\nproperty float z\n")
        f.write("property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
        for (x, y, z), (r, g, b) in zip(points, colors):
            f.write(f"{x:.6f} {y:.6f} {z:.6f} {int(r)} {int(g)} {int(b)}\n")
    return path


def write_obj_mesh(points, path, max_edge_factor=4.0):
    """Simple surface: 2.5D Delaunay triangulation of the XY projection."""
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    faces = []
    if len(points) >= 4:
        xy = points[:, :2]
        lo, hi = xy.min(axis=0), xy.max(axis=0)
        span = np.maximum(hi - lo, 1e-6)
        norm = (xy - lo) / span * 1000.0
        subdiv = cv2.Subdiv2D((0, 0, 1001, 1001))
        for p in norm:
            subdiv.insert((float(p[0]), float(p[1])))
        # median nearest-neighbour distance for edge filtering
        sample = norm[: min(len(norm), 400)]
        d = np.sqrt(((sample[:, None, :] - norm[None, :, :]) ** 2).sum(-1))
        d[d == 0] = np.inf
        med = np.median(d.min(axis=1))
        for tri in subdiv.getTriangleList():
            pts = [(tri[0], tri[1]), (tri[2], tri[3]), (tri[4], tri[5])]
            ids = []
            for x, y in pts:
                j = int(np.argmin(((norm - [x, y]) ** 2).sum(axis=1)))
                if np.linalg.norm(norm[j] - [x, y]) > 1.0:
                    ids = []
                    break
                ids.append(j)
            if len(set(ids)) < 3:
                continue
            edges = [np.linalg.norm(norm[ids[i]] - norm[ids[(i + 1) % 3]]) for i in range(3)]
            if max(edges) > max_edge_factor * max(med, 1e-6):
                continue
            faces.append(ids)
    with open(path, "w") as f:
        f.write("# Single-Pass Drone 3D mesh (2.5D Delaunay surface)\n")
        for x, y, z in points:
            f.write(f"v {x:.6f} {y:.6f} {z:.6f}\n")
        for a, b, c in faces:
            f.write(f"f {a+1} {b+1} {c+1}\n")
    return {"path": str(path), "faces": len(faces)}
