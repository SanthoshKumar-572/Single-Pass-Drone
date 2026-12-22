import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from drone3d.pipeline import run_pipeline
from drone3d.synthetic import make_demo_video
from drone3d.exporters import write_ply, write_obj_mesh
import numpy as np


def test_exporters(tmp_path):
    pts = np.random.default_rng(0).normal(size=(200, 3))
    cols = np.tile(np.array([[255, 0, 0]], dtype=np.uint8), (200, 1))
    ply = write_ply(pts, cols, tmp_path / "m.ply")
    assert "element vertex 200" in open(ply).read()
    mesh = write_obj_mesh(pts, tmp_path / "m.obj")
    assert mesh["faces"] > 0


def test_demo_pipeline(tmp_path):
    video = make_demo_video(str(tmp_path / "demo.mp4"), frames=48)
    result = run_pipeline(video, str(tmp_path / "out"), max_frames=48)
    m = result["metrics"]
    assert m["points_3d"] > 100
    assert m["mesh_faces"] > 0
    assert m["mean_reprojection_error_px"] < 4.0
    assert os.path.exists(result["ply"]) and os.path.exists(result["obj"])
    assert json.load(open(tmp_path / "out" / "metrics.json"))["points_3d"] == m["points_3d"]


def test_health():
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
    import app as web
    client = web.app.test_client()
    assert client.get("/api/health").get_json()["status"] == "ok"
    assert client.get("/").status_code == 200
