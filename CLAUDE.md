# CLAUDE.md

## What this is

Stereo-NEC (ICRA 2024, "Enhancing Stereo Visual-Inertial SLAM Initialization with Normal Epipolar
Constraints"). A fork of ORB-SLAM3 v1.0 restricted to the stereo-inertial EuRoC example, in which the
IMU initialization (`LocalMapping::InitializeIMU`) is replaced by:

1. gyroscope-bias estimation from normal epipolar constraints (`Optimizer::GyroscopeBiasOptimizer`,
   Ceres factor in `include/Gyro_bias_factor.hpp`),
2. inertial-only MAP refinement of bias / gravity / velocities (`Optimizer::InertialOptimization`),
3. 3-DoF translation-only BA with IMU-integrated rotations (`Optimizer::EstimateTranslation`,
   `include/Translation_factor.hpp`),
4. joint visual-inertial BA (`Optimizer::FullInertialBA`).

After each initialization the map is flagged `mbBadImu` and reset, so one sequence yields many
initialization windows. Each writes `results/init_traj(<kfId>)imuonly.csv` (after step 3) and
`results/init_traj(<kfId>)viba.csv` (after step 4): `t[s] x y z qx qy qz qw` of the IMU body.
`scripts/test_euroc.py` aligns each window to EuRoC ground truth with evo and prints mean/median
ATE (m) and RRE (deg) for "W/O VIBA" and "W/ VIBA". The stereo-inertial example also saves the full
frame trajectory `CameraTrajectory.txt` (EuRoC format, ns timestamps).

## Build

Deps: OpenCV >= 4.4, Eigen3, Pangolin, Ceres 1.14.0, Boost serialization, OpenSSL (`-lcrypto`).
`build.sh` builds `Thirdparty/{DBoW2,g2o,Sophus}`, untars `Vocabulary/ORBvoc.txt.tar.gz`, then the
main library `lib/libStereo_NEC.so` and `Examples/Stereo-Inertial/stereo_inertial_euroc`.
CMake uses `-march=native` (build where you run).

## Run

```
mkdir -p results
./Examples/Stereo-Inertial/stereo_inertial_euroc Vocabulary/ORBvoc.txt Examples/Stereo-Inertial/EuRoC.yaml \
    <EuRoC>/V1_02_medium Examples/Stereo-Inertial/EuRoC_TimeStamps/V102.txt
python3 scripts/test_euroc.py --est_folder_path=results/ --gt=<EuRoC>/V1_02_medium/mav0/state_groundtruth_estimate0/data.csv
```
The example is paced in real time (sleeps to the frame period) and runs without the viewer.
`results/` must exist in the working directory (paths are relative and hard-coded).

## Layout

- `src/LocalMapping.cc` — `InitializeIMU(priorG, priorA, bFIBA, isUsed)`; `isUsed=true` selects the
  Stereo-NEC path, `false` the original ORB-SLAM3 path (only used for monocular).
- `src/Optimizer.cc` — the new optimizers listed above (Ceres) alongside ORB-SLAM3's g2o code.
- `scripts/` — EuRoC downloader (dead URLs), `test_euroc.py`, `evaluate_init_euroc.sh` (all sequences).
- `evaluation/` — ORB-SLAM3's Python 2 ATE script and ground truth in cam frame (not used here).

## Docker

- `Dockerfile` — Ubuntu 22.04, apt OpenCV 4.5.4, Pangolin v0.8 and Ceres 1.14.0 from source, evo;
  builds the repo exactly as `build.sh` (with `-j8`). Default CMD is `docker/run_demo.sh`.
- `docker/fetch_euroc.sh <dir>` — the ETH asl-datasets server is gone; extracts
  `V1_02_medium.zip` (ASL format, 668 MB) from the ETH Research Collection `vicon_room1.zip` with HTTP
  range requests (`docker/remote_zip.py`) and unpacks it to `<dir>/V1_02_medium/mav0`.
- `docker/run_demo.sh` — runs the sequence (mounted at `/data`, outputs to `/out`), summarizes
  initialization timings, runs `scripts/test_euroc.py`,
  prints `[demo] RESULT: PASS|FAIL` (PASS = SLAM exits 0, init windows
  were written, and mean VIBA init ATE < 0.5 m). Env: `SEQ`, `TS`, `MAX_FRAMES`.

```
docker build --progress=plain -t osrr/apdowjn__stereo-nec:demo .
docker/fetch_euroc.sh /path/euroc
docker run --rm --name osrr_stereonec -v /path/euroc:/data -v /path/out:/out osrr/apdowjn__stereo-nec:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/apdowjn__stereo-nec:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/apdowjn__stereo-nec:demo osrr/apdowjn__stereo-nec:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
