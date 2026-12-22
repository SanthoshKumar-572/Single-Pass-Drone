# Viva Notes — Single-Pass Drone Video to 3D Model

## 2-minute explanation

"My project converts one drone video into a 3D model. First, the system
extracts sharp frames from the video and removes blurred frames using the
variance of Laplacian. Then SIFT detects feature points like building
corners and windows in each frame. Features are matched between consecutive
frames using BFMatcher with Lowe's ratio test. From matched points, the
Essential matrix gives the camera movement (rotation and translation)
between frames, using RANSAC to remove wrong matches. Finally,
triangulation converts matched 2D points into 3D points, forming a point
cloud. We export it as a PLY file, create a simple OBJ mesh, and view it
in a web viewer built with Flask and Three.js. Accuracy is measured by
reprojection error, about 1 pixel in our demo."

## Likely questions

**Q: What is Structure-from-Motion (SfM)?**
Recovering 3D structure and camera motion from a sequence of 2D images.

**Q: Why SIFT/ORB?**
They find repeatable corner/blob features that survive scale and rotation
changes between drone frames. SIFT is more accurate; ORB is faster.

**Q: What is the Essential matrix?**
It encodes the relative rotation and translation between two calibrated
cameras. `recoverPose` extracts R and t from it.

**Q: What is triangulation?**
A 3D point is found where the rays from two camera positions through the
same matched feature intersect.

**Q: What is reprojection error?**
Distance in pixels between a detected feature and the projected 3D point.
Lower means the model fits the images better.

**Q: Is the model in metres?**
Monocular SfM gives relative scale. We apply a scale factor from GPS or a
known distance to convert to metres. That is the honest limitation.

**Q: Why single pass?**
One flight pass is faster, cheaper and safer than multi-pass grid surveys;
the trade-off is sparser coverage of occluded sides.

**Q: What if the video is blurry / has no texture?**
Blurred frames are filtered; textureless scenes (water, plain walls) give
few features, so reconstruction can fail — the system reports this clearly.

**Q: Tools used?**
Python, OpenCV, NumPy, Flask, Three.js. Output PLY/OBJ opens in
MeshLab/Blender/CloudCompare.

**Q: Future scope?**
Bundle adjustment, dense MVS, GPS/IMU fusion, COLMAP integration,
real-time reconstruction.
