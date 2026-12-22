#!/usr/bin/env python3
"""CLI: python main.py --video drone.mp4 --out outputs/run1
        python main.py --demo --out outputs/demo
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from drone3d.pipeline import run_pipeline
from drone3d.synthetic import make_demo_video


def main():
    ap = argparse.ArgumentParser(description="Single-Pass Drone Video to 3D Model")
    ap.add_argument("--video", help="Path to drone video (mp4/mov/avi)")
    ap.add_argument("--demo", action="store_true", help="Use synthetic demo video")
    ap.add_argument("--out", default="outputs/run1", help="Output folder")
    ap.add_argument("--max-frames", type=int, default=60)
    ap.add_argument("--scale-factor", type=float, default=1.0,
                    help="Metric scale from GPS / known reference (default 1 = relative)")
    args = ap.parse_args()

    video = args.video
    if args.demo:
        video = os.path.join(args.out, "demo_drone_video.mp4")
        os.makedirs(args.out, exist_ok=True)
        make_demo_video(video)
        print(f"Demo video created: {video}")
    if not video:
        ap.error("Give --video <file> or use --demo")

    result = run_pipeline(video, args.out, max_frames=args.max_frames,
                          scale_factor=args.scale_factor)
    print(json.dumps(result["metrics"], indent=2))
    print(f"Point cloud : {result['ply']}")
    print(f"Mesh        : {result['obj']}")


if __name__ == "__main__":
    main()
