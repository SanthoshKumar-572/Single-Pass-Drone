"""Synthetic demo: create a fake drone-pass video so the project runs
without a real drone. A richly textured scene is viewed through a
slowly moving, slightly tilting window (simulating one drone pass)."""
import os
import cv2
import numpy as np


def make_scene(width=2200, height=1100, seed=42):
    rng = np.random.default_rng(seed)
    scene = np.full((height, width, 3), (210, 225, 235), dtype=np.uint8)  # sky/ground
    # ground texture
    for _ in range(2500):
        x, y = rng.integers(0, width), rng.integers(height // 2, height)
        cv2.circle(scene, (int(x), int(y)), int(rng.integers(2, 7)),
                   tuple(int(c) for c in rng.integers(40, 200, 3)), -1)
    # buildings with windows (strong corners for ORB/SIFT)
    for bx in range(80, width - 220, 260):
        bh = int(rng.integers(320, 560))
        top = height - bh
        color = tuple(int(c) for c in rng.integers(90, 210, 3))
        cv2.rectangle(scene, (bx, top), (bx + 200, height), color, -1)
        cv2.rectangle(scene, (bx, top), (bx + 200, height), (40, 40, 40), 3)
        for wy in range(top + 25, height - 35, 55):
            for wx in range(bx + 20, bx + 175, 45):
                shade = int(rng.integers(30, 90))
                cv2.rectangle(scene, (wx, wy), (wx + 26, wy + 34),
                              (shade, shade + 30, shade + 60), -1)
                cv2.rectangle(scene, (wx, wy), (wx + 26, wy + 34), (20, 20, 20), 1)
        cv2.putText(scene, f"B{bx//260+1}", (bx + 70, top + 45),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.1, (255, 255, 255), 3)
    return scene


def make_demo_video(path, frames=48, width=960, height=540, fps=12):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    scene = make_scene()
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height))
    if not writer.isOpened():
        raise RuntimeError("VideoWriter failed (mp4v codec unavailable)")
    max_x = scene.shape[1] - width - 40
    for i in range(frames):
        t = i / max(frames - 1, 1)
        x = int(20 + t * max_x)
        y = int(180 + 60 * np.sin(t * np.pi))  # gentle altitude change
        crop = scene[y:y + height, x:x + width].copy()
        # slight perspective tilt, like a drone camera looking down-forward
        src = np.float32([[0, 0], [width, 0], [width, height], [0, height]])
        shift = 18 * np.sin(t * 2 * np.pi)
        dst = np.float32([[shift, 0], [width - shift, 0], [width, height], [0, height]])
        crop = cv2.warpPerspective(crop, cv2.getPerspectiveTransform(src, dst), (width, height))
        writer.write(crop)
    writer.release()
    return path
