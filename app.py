#!/usr/bin/env python3
"""Web UI: upload a drone video (or run demo) -> view 3D point cloud.
Run: python app.py   then open http://127.0.0.1:5000
"""
import os
import sys
import uuid

from flask import Flask, jsonify, render_template, request, send_from_directory
from werkzeug.utils import secure_filename

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from drone3d.pipeline import run_pipeline
from drone3d.synthetic import make_demo_video

BASE = os.path.dirname(os.path.abspath(__file__))
UPLOAD_DIR = os.path.join(BASE, "uploads")
OUTPUT_DIR = os.path.join(BASE, "outputs")
ALLOWED = {"mp4", "mov", "avi", "mkv", "webm"}

app = Flask(__name__)
app.config["MAX_CONTENT_LENGTH"] = 300 * 1024 * 1024  # 300 MB


@app.get("/api/health")
def health():
    return jsonify({"status": "ok", "service": "drone-3d-model"})


@app.get("/")
def index():
    return render_template("index.html")


def _run(video_path, scale_factor=1.0):
    run_id = uuid.uuid4().hex[:10]
    out = os.path.join(OUTPUT_DIR, run_id)
    result = run_pipeline(video_path, out, scale_factor=scale_factor)
    return {
        "run_id": run_id,
        "metrics": result["metrics"],
        "ply_url": f"/outputs/{run_id}/model.ply",
        "obj_url": f"/outputs/{run_id}/model.obj",
        "points_url": f"/outputs/{run_id}/points.json",
    }


@app.post("/api/reconstruct")
def reconstruct():
    try:
        scale = float(request.form.get("scale_factor", 1.0))
    except ValueError:
        return jsonify({"error": "scale_factor must be a number"}), 400
    if request.form.get("demo") == "1":
        os.makedirs(UPLOAD_DIR, exist_ok=True)
        video = os.path.join(UPLOAD_DIR, f"demo_{uuid.uuid4().hex[:8]}.mp4")
        make_demo_video(video)
    else:
        file = request.files.get("video")
        if not file or not file.filename:
            return jsonify({"error": "Upload a video file or choose demo mode"}), 400
        ext = file.filename.rsplit(".", 1)[-1].lower()
        if ext not in ALLOWED:
            return jsonify({"error": f"Unsupported file type: .{ext}"}), 400
        os.makedirs(UPLOAD_DIR, exist_ok=True)
        video = os.path.join(UPLOAD_DIR, f"{uuid.uuid4().hex[:8]}_{secure_filename(file.filename)}")
        file.save(video)
    try:
        return jsonify(_run(video, scale_factor=scale))
    except Exception as exc:  # show a clear message in the UI
        return jsonify({"error": str(exc)}), 422


@app.get("/outputs/<run_id>/<path:filename>")
def output_file(run_id, filename):
    return send_from_directory(os.path.join(OUTPUT_DIR, secure_filename(run_id)), filename)


if __name__ == "__main__":
    app.run(host="127.0.0.1", port=int(os.environ.get("PORT", 5000)), debug=False)
