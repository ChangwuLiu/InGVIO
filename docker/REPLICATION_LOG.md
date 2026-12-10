---
venue: RAL
year: 2023
repo: ChangwuLiu__InGVIO
url: https://github.com/ChangwuLiu/InGVIO
commit: eca739e
paper: "InGVIO: A Consistent Invariant Filter for Fast and High-Accuracy GNSS-Visual-Inertial Odometry"
languages: C++, C
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.bash, docker/evaluate.py, docker/ingvio_headless.launch, docker/fetch_sample.sh
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: downloaded first 1.9 GB (130 s) of GVINS sports_field.bag (22 GB) via HTTP range from the Hugging Face mirror, reindexed
demo: "headless mono (default) / stereo InGVIO on 130 s of GVINS sports_field: KLT tracker + invariant filter + GNSS-VIO alignment, pose compared with RTK ground truth"
run_command: docker build -t osrr/changwuliu__ingvio:demo . && docker/fetch_sample.sh $DATA && docker run --rm --name osrr_ingvio -e ROS_MASTER_URI=http://localhost:11393 -v $DATA:/data osrr/changwuliu__ingvio:demo
result: success
result_detail: "sports_field first 130 s: GNSS-VIO aligned (yaw offset -114.7 deg), 2573 poses, 0 NaN; mono ATE RMSE 2.19 m (horiz 1.06 m) vs RTK over 168 m, stereo 2.07 m (horiz 0.88 m); SPP 2.18 m; 3.3 ms/2.4 ms per frame"
fixes: config files hard-code /home/lcw/... paths (symlinked in image); headless launch without RViz; 22 GB bag replaced by range-downloaded 1.9 GB prefix + rosbag reindex; added evaluator node (ATE vs pose_gt)
image_size: 3.27 GB
build_minutes: 2
work_minutes: 30
date: "2026-12-05"
---

## Summary
InGVIO (ROS 1 Noetic catkin workspace with camera_model, feature_tracker, a vendored gnss_comm and
ingvio_estimator) builds cleanly in a `ros:noetic-ros-base-focal` image with apt dependencies
(SuiteSparse, glog, OpenCV 4, Eigen). The paper's GVINS sports_field sequence (22 GB) was too large,
so the first 1.9 GB (130 s) was range-downloaded from the GVINS Hugging Face mirror and reindexed.
On that prefix, both the mono and stereo filters initialise gravity, synchronise GNSS time,
complete the batch GNSS-VIO alignment and track the RTK ground truth to about 2 m 3D RMSE
(about 1 m horizontally) without NaNs or divergence.

## Repository
- The repo is the `src/` of a catkin workspace. The root `CMakeLists.txt` is a symlink to the catkin toplevel.cmake.
- Entry points: `roslaunch ingvio_estimator ingvio_{mono,stereo}_{sf,fw}.launch` (tracker + filter + RViz).
- Data: GVINS datasets (`config/sportsfield`) or the authors' fixed-wing bags (Tsinghua cloud, password-protected).
- No Dockerfile, no tests beyond gtest programs that are built but not wired to CTest.

## Steps
1. Read README, launch files and configs. `ingvio_*.yaml` hard-code `/home/lcw/VIO/ws_ingvio/src/config/...`.
   Fix: in the image, `/home/lcw/VIO/ws_ingvio/src` is a symlink to `/ws/src/InGVIO`, so no upstream file is edited.
2. Data: the GVINS-Dataset README now points to Hugging Face (`Shawn202606/GVINS-Dataset`). Bags are
   17-36 GB. I range-downloaded bytes 0..1.9e9 of `sports_field.bag` (6 parallel curl ranges, about 5 min).
3. Dockerfile: `ros:noetic-ros-base-focal` plus `libsuitesparse-dev libgoogle-glog-dev libopencv-dev` and
   ROS cv_bridge/image_transport/tf/tf_conversions/eigen_conversions. `catkin_make -DCMAKE_BUILD_TYPE=Release`
   built everything on the first try (about 45 s compile).
4. `docker/run_demo.bash`: the first run failed because `rosbag reindex --output-dir` needs an existing
   directory (`FileNotFoundError .../reindexed/sports_field_head.bag`). Fixed with `mkdir -p`. The reindexed
   bag is 130 s long with 35550 messages.
5. Headless launch (`docker/ingvio_headless.launch`, no RViz) and `docker/evaluate.py`. The evaluator records
   `/ingvio_estimator/pose_w`, `pose_gt` (RTK lat/lon/alt that the filter transforms into its world frame after
   alignment) and `pose_spp`. It interpolates the filter position at the GT stamps and reports ATE. The bag is
   played at 1x without `--clock`, because GnssSync pairs IMU stamps with wall time.
6. Ran mono (default) and stereo (`-e MODE=stereo`): both PASS.

## Result
Mono:
```
[ImuPropagator]: Gravity in body init: gx = 1.51202 gy = 9.6988 gz = 0.203542
[GvioAligner]: Start batch alignment ...
[GvioAligner]: Yaw offset from north = -114.687 (deg)
[GvioAligner]: Refined anchor in ECEF = -2.42594e+06  5.38083e+06  2.40896e+06 (m)
[IngvioFilter]: One loop mono callback: 3.29748 (ms)
[eval] {"w": 2573, "gt": 1228, "spp": 1230, "duration_s": 128.65, "path_length_m": 183.67, "nan": 0, "gt_matched": 1228, "gt_span_s": 122.9, "gt_path_m": 168.54, "ate_rmse_m": 2.194, "ate_max_m": 3.049, "horiz_rmse_m": 1.058, "final_err_m": 1.874, "spp_rmse_m": 2.188}
[demo] poses=2573 gnss_aligned=True gt_matched=1228 ATE_RMSE=2.194 m horiz_RMSE=1.058 m SPP_RMSE=2.188 m path=168.5 m
[demo] RESULT: PASS
```
Stereo:
```
[GvioAligner]: Yaw offset from north = -123.512 (deg)
[IngvioFilter]: One loop stereo callback: 2.35649 (ms)
[demo] poses=2573 gnss_aligned=True gt_matched=1248 ATE_RMSE=2.075 m horiz_RMSE=0.881 m SPP_RMSE=2.175 m path=171.0 m
[demo] RESULT: PASS
```
PASS criterion: more than 100 poses, no NaN, GNSS-VIO aligned (GT published in the world frame) and ATE RMSE < 20 m.
Per-run CSVs (`pose_w/gt/spp.csv`), `summary.json` and the estimator log are written to `$DATA/ingvio_out_<mode>/`.

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ChangwuLiu__InGVIO.git
cd ChangwuLiu__InGVIO
docker build --progress=plain -t osrr/changwuliu__ingvio:demo .
docker/fetch_sample.sh $DATA     # 1.9 GB
docker run --rm --name osrr_ingvio -e ROS_MASTER_URI=http://localhost:11393 \
    -v $DATA:/data osrr/changwuliu__ingvio:demo
# stereo: add -e MODE=stereo ; partial play: -e DURATION=60
```
The first run reindexes the truncated bag in place, which takes about 1-2 min.

## Limitations / notes
- Only the first 130 s of the 25 min sports_field sequence was used. The paper's full-sequence accuracy numbers,
  the other GVINS sequences and the fixed-wing dataset (password-protected Tsinghua cloud) were not evaluated.
- On this short window, the 3D error (about 2 m) is similar to SPP. Horizontal error is about 1 m, and most of
  the 3D error is vertical. Do not compare this directly with the paper's full-run results.
- The "consistency" claims (NEES) were not evaluated. The filter covariance is not published on a topic.
- CPU only. The container runs as root, so the reindexed bag and outputs in the data dir are root-owned.
- The gtest unit programs (`test_*`) are built but were not run.
