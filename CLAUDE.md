# CLAUDE.md

## What this is

FBUS-EKF (IROS 2021, "An Open-Source, Fiducial-Based, Underwater Stereo Visual-Inertial
Localization Method with Refraction Correction", CASIA). A stereo camera + IMU behind a flat
underwater housing port detects ArUco (ARUCO_MIP_36h12) markers whose poses in the world are
known (marker map). Marker corners are triangulated with a refractive (air/glass/water, flat
port) ray model, the marker pose in the left camera is computed from the 4 corners, and an
error-state EKF fuses this pose with IMU data to estimate the 6-DoF IMU pose.

Two implementations:
- `matlab/` (tested with MATLAB 2017b): fusion part only. `FBUS_EKF.m` is the main script;
  input is recorded marker poses (`dataset/*/image.txt`), IMU (`imu.txt`); `fusion.txt` is the
  authors' C++ filter output for comparison; `corners.txt` holds the recorded corners
  (land: 3D corners in the left camera; water: undistorted normalized stereo image coordinates).
  `YAML.m` reads `config/camerainfo.yml` through Java SnakeYAML (`java/snakeyaml-1.9.jar`).
- `C++/` (Ubuntu 18.04): full live system. `src/main.cpp` drives an INDEMIND stereo-IMU module
  through the closed-source IMSEE-SDK (`driver/IMSEE-SDK/lib/x86-64/libindemind.so`, needs
  OpenCV 3.4 + libMNN.so, not shipped). `src/vision.cpp` = ArUco detection/tracking,
  `NormalTriangulation()` (air) and `RefractionTriangulation()` (underwater, selected by
  `underwater_mode_enable` in `config/paramconfig.yml`), `ComputeMarkerPose()`;
  `src/filter.cpp` = EKF thread; `src/visualizer.cpp` = Pangolin viewer.
  Config: `config/camerainfo.yml`, `paramconfig.yml` (vision/refraction/EKF params),
  `markersetup.yml` (marker map), `arucoConfig.yml`. Run from `C++/` (relative paths).

## Build (upstream)

Deps: Eigen3, OpenCV 3.4.3 (hard-coded `/usr/local/share/OpenCV`), ArUco 3.1.x
(`/usr/local/share/aruco`), yaml-cpp, glog, Pangolin. `cd C++ && mkdir build && cd build &&
cmake .. && make` -> `C++/build/bin/FBUS_EKF`. Needs the INDEMIND camera to run.

## Docker (replication)

- `Dockerfile` (root): Ubuntu 18.04, OpenCV 3.4.3 + ArUco 3.1.12 + Pangolin v0.6 from source,
  GNU Octave 4.2 (upstream `YAML.m` classdef/Java wrapper does not load in Octave; replaced by
  `docker/octave/yaml_read_simple.m` in the generated script). Compile/link-checks the upstream CMake
  project (`docker/build_upstream.sh`, `-Wl,--allow-shlib-undefined` because libMNN.so is
  missing) and builds `docker/refraction_replay.cpp` against upstream `vision.cpp`/`filter.cpp`
  (at -O0: the YAML->Eigen `decode()` functions lack `return true` and fail at -O2).
- vision.cpp calls `aruco::DFCMarkerTracker::trackFBUSEKF()`, which exists only in the authors'
  private ArUco fork; `docker/patch_aruco.sh` re-creates it as a wrapper around stock `track()`.
- `docker/run_demo.sh` (default CMD), CPU-only, headless:
  1. generates a headless copy of `matlab/FBUS_EKF.m` (drops clc/clear/figure/plots, dataset
     from `$FBUS_DATASET`), appends `docker/octave/ekf_metrics.m`, runs it in Octave on the land
     and underwater datasets; reports Octave-EKF vs authors' C++ `fusion.txt` and vs vision-only.
  2. `refraction_replay` (under `xvfb-run`, VISION's constructor opens a HighGUI window) replays
     the underwater `corners.txt` through `RefractionTriangulation()` (paper), the same with all
     refractive indices = 1 (no correction) and `NormalTriangulation()`, then `ComputeMarkerPose()`.
     With `C++/config/camerainfo1.yml` the refraction mode reproduces the authors' `image.txt`
     exactly (the other two calibration files do not).
  3. re-runs the Octave EKF on the marker poses of each mode and compares the trajectories.
  Ends with `[demo] RESULT: PASS|FAIL`.

```
docker build --progress=plain -t osrr/casia-roboticfish__fbus-ekf:demo .
docker run --rm --name osrr_fbusekf osrr/casia-roboticfish__fbus-ekf:demo
```

No ground truth is bundled (no motion capture), and no raw images: the localization accuracy
tables of the paper cannot be recomputed; the demo reports consistency/geometry metrics instead.
