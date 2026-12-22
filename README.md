# Single-Pass Drone Video to Accurate 3D Model Generation System

A college project that converts **one drone pass video** into a 3D model
(point cloud + mesh) using Structure-from-Motion (SfM) with OpenCV.

**Author:** Santhosh Kumar R — B.Tech Information Technology, VSB Engineering College, Karur

## What it does

```
Drone video (single pass)
  -> 1. Frame extraction        (sharp frames only, blur filter)
  -> 2. Feature detection       (SIFT, fallback ORB)
  -> 3. Feature matching        (BFMatcher + Lowe ratio test)
  -> 4. Camera pose estimation  (Essential matrix + recoverPose, RANSAC)
  -> 5. Triangulation           (matched 2D points -> 3D points)
  -> 6. Outlier filtering       (reprojection error + percentile filter)
  -> 7. Metric scaling          (optional GPS / known-distance factor)
  -> 8. Export                  (model.ply, model.obj, metrics.json)
  -> 9. Web viewer              (Flask + Three.js point-cloud viewer)
```

## Project structure

```
drone-3d-model/
├── app.py                  # Flask web UI (upload video, view 3D model)
├── main.py                 # Command-line interface
├── drone3d/
│   ├── pipeline.py         # SfM pipeline (frames -> features -> 3D)
│   ├── synthetic.py        # Synthetic demo video generator
│   └── exporters.py        # PLY point cloud + OBJ mesh export
├── templates/index.html    # Web page
├── static/viewer.js        # Three.js 3D viewer
├── tests/test_pipeline.py  # Automated tests
├── requirements.txt
└── outputs/                # Generated models (git-ignored)
```

## Setup

```bash
git clone https://github.com/SanthoshKumar-572/Single-Pass-Drone.git
cd Single-Pass-Drone
python -m venv .venv
# Windows: .venv\Scripts\activate   |   Linux/Mac: source .venv/bin/activate
pip install -r requirements.txt
```

## Run

### Option A — Web UI (best for demo/viva)

```bash
python app.py
# open http://127.0.0.1:5000
# Click "Run Synthetic Demo" OR upload your drone video
```

### Option B — Command line

```bash
# Synthetic demo (no drone needed)
python main.py --demo --out outputs/demo

# Real drone video
python main.py --video my_drone_video.mp4 --out outputs/run1

# With metric scale from GPS / known reference distance
python main.py --video my_drone_video.mp4 --out outputs/run1 --scale-factor 12.5
```

### Tests

```bash
pip install pytest
python -m pytest -q
```

## Outputs

| File | Meaning |
|---|---|
| `model.ply` | Coloured 3D point cloud (open in MeshLab / CloudCompare / Blender) |
| `model.obj` | Simple surface mesh (2.5D Delaunay triangulation) |
| `metrics.json` | Frames used, matches, inliers, 3D points, mesh faces, reprojection error |
| `points.json` | Points for the web viewer |
| `frames/` | Extracted sharp frames |

Demo result (synthetic video): 48 frames, 28,723 matches, 7,184 inliers,
**2,231 3D points, 1,777 mesh faces, mean reprojection error ≈ 1.01 px**.

## How to fly for a good model

1. Slow, steady single pass with **60–80% overlap** between frames.
2. Textured surfaces (buildings, ground details) — plain water/sky gives no features.
3. Avoid fast turns, motion blur and rolling-shutter wobble.
4. Keep the subject in frame; good daylight.
5. For metric accuracy, note GPS positions or one known distance in the scene.

## About "accurate" (important limitation)

Monocular SfM recovers the **shape** of a scene but only up to an unknown
scale — 1 unit in the model is not automatically 1 metre. This project
therefore supports a **scale factor** from GPS/telemetry distance between
frames, a ground control point, or a known object size. With that reference,
measurements become metric. Without it, the model is geometrically correct
but in relative units. Accuracy is reported with mean reprojection error
(lower = better, demo ≈ 1 px).

Other limitations: sparse (not dense) reconstruction; no bundle adjustment;
pairwise pose chaining can drift on long flights; mesh is a simple 2.5D
surface, not a watertight solid.

## Future work

- Bundle adjustment + pose-graph optimisation (reduce drift)
- Dense reconstruction (MVS) and texturing
- GPS/IMU fusion for automatic metric scaling and georeferencing
- COLMAP/OpenMVS integration for production-grade accuracy
- Real-time preview during flight

## Viva explanation (simple words)

See [docs/VIVA.md](docs/VIVA.md) — 2-minute explanation, likely questions
and answers.
