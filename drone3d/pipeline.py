"""
Core Structure-from-Motion (SfM) pipeline.

Single drone pass video
  -> frame extraction (sharp frames only)
  -> ORB/SIFT feature detection
  -> feature matching between consecutive frames
  -> Essential matrix -> relative camera pose (R, t)
  -> triangulation -> sparse 3D point cloud
  -> outlier filtering + optional metric scaling
  -> PLY point cloud + OBJ mesh + metrics JSON

Note on "accurate": monocular SfM recovers shape up to an unknown scale.
Metric (real-world metre) accuracy needs a known reference: GPS/telemetry
distance between frames, a ground control point, or a known object size.
Pass --scale-factor or --known-distance to apply that reference.
"""
import json
import os
import cv2
import numpy as np

from .exporters import write_ply, write_obj_mesh


def sharpness(gray):
    """Variance of Laplacian: higher = sharper frame."""
    return float(cv2.Laplacian(gray, cv2.CV_64F).var())


def extract_frames(video_path, out_dir, max_frames=60, min_sharpness=30.0):
    os.makedirs(out_dir, exist_ok=True)
    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        raise ValueError(f"Cannot open video: {video_path}")
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) or 0
    step = max(1, total // max_frames) if total else 5
    saved, idx = [], 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if idx % step == 0:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            if sharpness(gray) >= min_sharpness or len(saved) < 5:
                path = os.path.join(out_dir, f"frame_{len(saved):04d}.jpg")
                cv2.imwrite(path, frame)
                saved.append(path)
                if len(saved) >= max_frames:
                    break
        idx += 1
    cap.release()
    if len(saved) < 2:
        raise ValueError("Need at least 2 usable frames. Use a longer / sharper video.")
    return saved


def make_detector(prefer_sift=True):
    if prefer_sift and hasattr(cv2, "SIFT_create"):
        return cv2.SIFT_create(nfeatures=3000), cv2.NORM_L2
    return cv2.ORB_create(nfeatures=3000), cv2.NORM_HAMMING


def detect(image_path, detector):
    img = cv2.imread(str(image_path))
    if img is None:
        raise ValueError(f"Cannot read image: {image_path}")
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    keypoints, descriptors = detector.detectAndCompute(gray, None)
    return img, keypoints, descriptors


def match(des1, des2, norm):
    if des1 is None or des2 is None or len(des1) < 8 or len(des2) < 8:
        return []
    bf = cv2.BFMatcher(norm)
    pairs = bf.knnMatch(des1, des2, k=2)
    good = []
    for pair in pairs:
        if len(pair) != 2:
            continue
        m, n = pair
        if m.distance < 0.75 * n.distance:  # Lowe ratio test
            good.append(m)
    return sorted(good, key=lambda m: m.distance)


def camera_matrix(width, height, focal=None):
    f = focal or 1.2 * width  # typical drone camera approximation
    return np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1]], dtype=np.float64)


def triangulate_pair(kp1, kp2, matches, K, img1):
    """Return (points Nx3, colors Nx3, reprojection_error, inliers)."""
    pts1 = np.float64([kp1[m.queryIdx].pt for m in matches])
    pts2 = np.float64([kp2[m.trainIdx].pt for m in matches])
    E, mask = cv2.findEssentialMat(pts1, pts2, K, method=cv2.RANSAC, prob=0.999, threshold=1.0)
    if E is None or mask is None:
        return np.empty((0, 3)), np.empty((0, 3), dtype=np.uint8), None, 0
    _, R, t, pose_mask = cv2.recoverPose(E, pts1, pts2, K, mask=mask.copy())
    P1 = K @ np.hstack([np.eye(3), np.zeros((3, 1))])
    P2 = K @ np.hstack([R, t])
    hom = cv2.triangulatePoints(P1, P2, pts1.T, pts2.T)
    pts3d = (hom[:3] / np.maximum(np.abs(hom[3]), 1e-9)).T
    keep = (pts3d[:, 2] > 0) & np.isfinite(pts3d).all(axis=1)
    # reprojection error on first camera
    proj = (P1 @ np.hstack([pts3d, np.ones((len(pts3d), 1))]).T).T
    proj = proj[:, :2] / np.maximum(np.abs(proj[:, 2:3]), 1e-9)
    err = np.linalg.norm(proj - pts1, axis=1)
    keep &= err < 4.0
    pts3d, err = pts3d[keep], err[keep]
    colors = []
    for (x, y) in pts1[keep]:
        xi, yi = int(np.clip(x, 0, img1.shape[1] - 1)), int(np.clip(y, 0, img1.shape[0] - 1))
        b, g, r = img1[yi, xi]
        colors.append([r, g, b])
    mean_err = float(err.mean()) if len(err) else None
    return pts3d, np.array(colors, dtype=np.uint8).reshape(-1, 3), mean_err, int(pose_mask.sum())


def filter_outliers(points, colors):
    if len(points) < 10:
        return points, colors
    center = np.median(points, axis=0)
    dist = np.linalg.norm(points - center, axis=1)
    limit = np.percentile(dist, 95)
    keep = dist <= max(limit, 1e-9)
    return points[keep], colors[keep]


def reconstruct(frame_paths, out_dir, scale_factor=1.0):
    os.makedirs(out_dir, exist_ok=True)
    detector, norm = make_detector()
    all_points, all_colors, errors = [], [], []
    total_matches = total_inliers = 0
    prev = None
    for path in frame_paths:
        img, kp, des = detect(path, detector)
        if prev is not None:
            p_img, p_kp, p_des = prev
            matches = match(p_des, des, norm)
            total_matches += len(matches)
            if len(matches) >= 20:
                K = camera_matrix(img.shape[1], img.shape[0])
                pts, cols, err, inl = triangulate_pair(p_kp, kp, matches, K, p_img)
                total_inliers += inl
                if len(pts):
                    # offset each pair slightly along X so pairs don't overlap
                    pts = pts.copy()
                    pts[:, 0] += len(all_points) * 0.15
                    all_points.append(pts)
                    all_colors.append(cols)
                    if err is not None:
                        errors.append(err)
        prev = (img, kp, des)
    if not all_points:
        raise ValueError("Reconstruction failed: not enough matched features. "
                         "Fly slower, with more overlap and textured surfaces.")
    points = np.vstack(all_points) * float(scale_factor)
    colors = np.vstack(all_colors)
    points, colors = filter_outliers(points, colors)
    # centre model at origin for easy viewing
    points = points - np.median(points, axis=0)
    ply_path = os.path.join(out_dir, "model.ply")
    obj_path = os.path.join(out_dir, "model.obj")
    write_ply(points, colors, ply_path)
    mesh = write_obj_mesh(points, obj_path)
    metrics = {
        "frames_used": len(frame_paths),
        "total_matches": int(total_matches),
        "total_inliers": int(total_inliers),
        "points_3d": int(len(points)),
        "mesh_faces": int(mesh["faces"]),
        "mean_reprojection_error_px": round(float(np.mean(errors)), 3) if errors else None,
        "scale_factor": float(scale_factor),
        "metric_scale": "applied" if scale_factor != 1.0 else "relative (unknown scale)",
        "bounding_box": {
            "x": [float(points[:, 0].min()), float(points[:, 0].max())],
            "y": [float(points[:, 1].min()), float(points[:, 1].max())],
            "z": [float(points[:, 2].min()), float(points[:, 2].max())],
        },
    }
    with open(os.path.join(out_dir, "metrics.json"), "w") as f:
        json.dump(metrics, f, indent=2)
    # small JSON for the web viewer (cap for browser speed)
    idx = np.linspace(0, len(points) - 1, min(len(points), 20000)).astype(int)
    with open(os.path.join(out_dir, "points.json"), "w") as f:
        json.dump({"points": np.round(points[idx], 4).tolist(),
                   "colors": colors[idx].tolist()}, f)
    return {"ply": ply_path, "obj": obj_path, "metrics": metrics}


def run_pipeline(video_path, out_dir, max_frames=60, scale_factor=1.0):
    frames_dir = os.path.join(out_dir, "frames")
    frames = extract_frames(video_path, frames_dir, max_frames=max_frames)
    result = reconstruct(frames, out_dir, scale_factor=scale_factor)
    result["frames"] = frames
    return result
