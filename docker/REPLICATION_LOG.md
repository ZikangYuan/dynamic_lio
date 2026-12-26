---
venue: IROS
year: 2025
repo: ZikangYuan__dynamic_lio
url: https://github.com/ZikangYuan/dynamic_lio
commit: 4e91af4
paper: "LiDAR-Inertial Odometry in Dynamic Driving Scenarios using Label Consistency Detection"
languages: C++
ros: ROS 1 Noetic
upstream_docker: "none for this system (SC-PGO/docker is the old A-LOAM Dockerfile for Kinetic)"
replication_files: Dockerfile, Dockerfile.dockerignore, docker/
base_image: ros:noetic-ros-core-focal
gpu_required: "no"
data: "downloaded 7.9 GB: three complete UTBM bags without images (5.9 GB) with the authors' ground truth; the scans and labels of five SemanticKITTI windows (2.0 GB)"
demo: "the released node on the three UTBM sequences of the paper that are public without images, scored with the ATE of Table V; besides, the detection functions on the five SemanticKITTI windows (stand-in driver, informative)"
run_command: docker build -t osrr/zikangyuan__dynamic_lio:demo . && python3 docker/fetch_data.py <data> && docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out osrr/zikangyuan__dynamic_lio:demo
result: partial
result_detail: "released node, ATE of each run / paper: utbm_1 668, 668, 345 / 13.92 m; utbm_2 diverged, 18.62 / 16.09 m; utbm_3 75.8, 76.0, 76.7 / 9.10 m; limit 1.25 x paper, demo prints FAIL; on a second computer 8.84, 16.90 and 76.68 m (the result depends on the timing of the first two seconds), demo also prints FAIL; with the lost motion compensation restored and the dynamic points kept: 11.42 and 10.92, 21.06 and 21.21, 9.18, 9.21 and 9.18 m (paper without removal 13.76, 17.05, 9.66); UTBM config is ours, none upstream; the sequences with a released config were not run (download not possible within the limits)"
fixes: "libgtsam-unstable-dev also needed for find_package(GTSAM); UTBM config made from the authors' SR-LIO; velodyne converter as a nodelet; headless launch; a player that waits for the node"
image_size: 4.27 GB
build_minutes: 13
work_minutes: 205
date: "2026-12-24"
---

## Summary

Dynamic-LIO is a LiDAR-inertial odometry node for ROS 1. It labels the points of moving objects by comparing ground labels with the map, and leaves them out of the map.

The code builds and runs, but **the released node does not reach the accuracy of the paper on the three UTBM sequences tested**. The errors are 345 to 668 m on utbm_1 (paper 13.92) and 76 to 77 m on utbm_3 (9.10). On utbm_2 one run diverged and one gave 18.62 m (16.09), within the limit. The criterion was fixed before the first run and asks for all three, so the demo prints `FAIL`.

Tests with changed code show two reasons:

- **The motion compensation is lost.** The node computes a compensated copy of each sweep and then uses the original one. With this one line corrected, utbm_3 goes from 76 to 12 m.
- **On UTBM the removal of dynamic points makes the odometry unstable.** With the line corrected and the dynamic points kept, no run diverged, and the two or three runs of each sequence agree: 10.9 to 11.4, 21.1 to 21.2 and 9.2 m. This is near the paper's own values without removal (13.76, 17.05, 9.66). With removal, some runs diverge.

**A later test on a second computer changed the picture for utbm_1 and utbm_2.** There the released node gives 8.84, 16.90 and 76.68 m: only utbm_3 misses the limit. The result depends on whether the node keeps up with the data in the first two seconds, see "Test of this branch" at the end. The sections before it describe the first computer.

This is not a full test of the paper. The four sequences of the datasets with a released config (Urban-Nav, ULHK-CA) were not run, because their data could not be downloaded within our limits, and **the UTBM config is ours**.

## Repository

- `sr_lio/`: the odometry node. `SC-PGO/`: loop closure (SC-A-LOAM with changes), a separate node.
- Configs only for ULHK-CA and Urban-Nav. The launch file for UTBM was deleted in commit f1fa369, and the config that it names was never in the repository.
- No evaluation scripts, no tests, no code for SemanticKITTI. In issue 18 the author says that the LiDAR-only code used for KITTI is lost. So nobody can reproduce Tables II, III, VI and VII with the released code alone.
- The numbers below come from arXiv 2407.03590v2 (14 pages). The IROS version (8 pages) was not available for comparison.

## Steps

1. **Data.** Which sequences of Table I can be had within 10 GB?

   | sequences | access | size | used |
   |---|---|---|---|
   | UTBM 1, 2, 3 (without images) | open | 3.1, 1.6, 1.1 GB | yes, complete |
   | SemanticKITTI, five windows | open, by HTTP ranges | 2.0 GB | yes, complete |
   | Urban-Nav TST ("urban 1") | open on Dropbox, but only the whole bag; reading parts of it is refused after a few requests | bag of 35.2 GB; the 7848 chunks that hold the LiDAR topic have 12.26 GB | no, tried, see Limitations |
   | Urban-Nav Whampoa, ULHK-CA | open, Dropbox | bags of 60 to 67 GB | no |
   | NCLT, 2012 days | open | LiDAR from 11 GB | no |

   KAIST urban08 and NCLT 2013-01-10, which we already had, are not in this paper.
2. **Pass criterion, written before the first build and run, unchanged.** Released node on utbm_1, 2 and 3: poses for at least 97 % of the scans and ATE at most 1.25 times "Ours" in Table V. ATE is the RMSE of the position after a rigid alignment without scale. No loop closure: the paper adds it only for the comparison of Table IV.
3. **Config for UTBM.** `docker/config/utbm.yaml` is `config/utbm.yaml` of SR-LIO, by the same authors (gravity, extrinsics, noise), plus the five range image keys of this repository's `urban_nav.yaml`, which is for the same LiDAR model.
4. **Build.** One failure: `find_package(GTSAM)` stops because the CMake files of `libgtsam-dev` 4.0.3 name a library of another package. `libgtsam-unstable-dev` solves it.
5. **Headless run.** `docker/headless.launch` has the node, the Velodyne converter with the parameters of the deleted launch file (on Noetic it exists only as a nodelet) and, if wanted, the loop closure node.
6. **Player.** The node drops scans when it is late. `docker/play.py` sends every message in order but waits when it is 1 s of data ahead. All completed runs have 99.5 to 99.6 % of the poses, and the largest gap is one sweep. The missing ones are the 3 s of static initialisation.
7. **First runs** of the released node failed. Until the estimate diverged, the errors inside windows of about 100 s were only a few metres, but the heading was lost, so I read the code.
8. **Lost motion compensation.** `buildFrame()` in `lioOptimization.cpp` compensates `frame` and then calls `new cloudFrame(const_frame, cur_state)`. In SR-LIO the same call gets the compensated sweep. `transformPoint()` is lost in the same way, so the first sweep enters the map without the extrinsics.
9. **Few ground labels.** The ground test accepts an angle of 1 degree (`cloudProcessing.cpp:758`); the paper gives 5 as example. The UTBM LiDAR is tilted by 3 to 4.4 degrees (plane fits on seven scans). Only 6 % of the points get the ground label, and more than half are called dynamic. With 5 degrees it is 35 % ground, but still about 40 % dynamic.
10. **Divergence.** When no plane is found, `stateEstimation()` returns before the map is updated. With no map near it the node then follows the IMU alone and never recovers. It hangs when a coordinate passes 32.7 km, probably in the `short` loop counters of `searchNeighbors()`, as in Semi-Elastic-LIO by the same authors (inferred from the last poses, not from a debugger).
11. **Runs differ.** The same binary gave 668, 668 and 345 m on utbm_1. The trajectories are equal up to about sweep 26 and then differ by millimetres. A likely reason: `standardCloudHandler()` chooses the down-sampling of a new sweep from the number of sweeps already *processed*, so the change after 20 sweeps depends on the timing. This was not tested then; it is confirmed below. Where the odometry is stable the effect is small.

**Changed nodes** (`docker/build_variants.sh`), all outside the criterion and chosen after the first results: `lio_deskew` (compensation restored), `lio_paper` (also 5 degrees), `lio_deskew_keep` (compensation restored, dynamic points stay in the maps).

## Result

Default command, final image (47 minutes, load 10 to 15):

```
[demo] utbm_1: ATE 345.12 m, paper 13.92, limit 17.40: NOT MET
[demo] utbm_1: 9221 poses for 9259 scans (99.6%), 3031 scored, largest gap 0.11 s; horizontal ATE 325.11 m
[demo] utbm_2: ATE 18.62 m, paper 16.09, limit 20.11: ok
[demo] utbm_2: 9552 poses for 9590 scans (99.6%), 3073 scored, largest gap 0.11 s; horizontal ATE 17.55 m
[demo] utbm_3: ATE 76.00 m, paper 9.10, limit 11.38: NOT MET
[demo] utbm_3: 7149 poses for 7188 scans (99.5%), 2333 scored, largest gap 0.11 s; horizontal ATE 75.98 m
[demo] RESULT: FAIL
```

All runs, in their order. ATE in m; "div." means that the estimate diverged and the node hung:

| | utbm_1 | utbm_2 | utbm_3 |
|---|---|---|---|
| **paper, Table V** | 13.92 | 16.09 | 9.10 |
| limit | 17.40 | 20.11 | 11.38 |
| **released node** | 668.17, 668.17, 345.12 | div., 18.62 | 75.83, 76.00, 76.68 |
| `lio_deskew` | div., 137.43 | 45.53 | 12.00, 12.23 |
| `lio_paper` | 11.64 | div. | 12.62 |
| **paper, Table VIII, dynamic points not removed** | 13.76 | 17.05 | 9.66 |
| `lio_deskew_keep` | 11.42, 10.92 | 21.06, 21.21 | 9.18, 9.21, 9.18 |

- The 5 degrees alone, without the compensation, give 73.47 m on utbm_3. So the compensation is the main point there.
- `lio_deskew` with the noise values of `urban_nav.yaml` gives 14.73 m on utbm_3, so our choice of the UTBM values is not the reason for the failure.
- The last value of utbm_3 for the released node and for `lio_deskew_keep` is a later rerun with the final image (99.5 % of the poses in both).
- One of the two 668 m runs, the 137 m run, and the runs of `lio_paper` and of the 5 degrees alone used nodes that also printed counters. The UTBM runs of `lio_deskew` and `lio_paper` were made with nodes compiled outside the final image, from the same changes.
- `lio_deskew` is worse than the released node on utbm_2 (45.53 and 18.62 m, one completed run each), so the compensation does not help everywhere while the removal is on.
- **Loop closure** (`LOOP=1`, `lio_deskew`, utbm_3): 12.23 m before and 2.38 m after, with 51 loops accepted. The node of `SC-PGO/` works. The paper has no value for this.
- A second script, written separately, gives the same ATE within 0.02 m on eleven of the thirteen odometry runs checked, and 668.01 and 345.05 m for the two bad runs of utbm_1.

### SemanticKITTI (stand-in)

The authors' code for this dataset is lost, so **these are not results of the paper's system**. `docker/kitti_windows.cpp` calls the detection and map functions of the node, unchanged, with SuMa poses instead of LiDAR-only odometry. Every point of a sweep is then labelled against the map, and PR and RR (preservation and rejection rate) are computed as in ERASOR, with a ground truth map built here from the SemanticKITTI labels. The config is ours.

| window | paper PR / RR | released code | ground angle 5 degrees | 5 degrees and line numbers from the point order | no removal |
|---|---|---|---|---|---|
| 00 | 90.36 / 90.73 | 78.13 / 76.52 | 81.58 / 62.13 | 86.26 / 50.19 | 93.43 / 5.55 |
| 01 | 88.43 / 88.41 | 79.94 / 86.62 | 82.11 / 69.47 | 86.04 / 63.06 | 90.69 / 6.74 |
| 02 | 88.25 / 86.22 | 74.22 / 79.86 | 78.63 / 66.25 | 84.77 / 53.94 | 91.65 / 8.11 |
| 05 | 90.31 / 85.84 | 75.82 / 78.60 | 80.03 / 68.47 | 86.04 / 58.76 | 93.51 / 6.93 |
| 07 | 89.28 / 87.34 | 78.50 / 79.25 | 83.52 / 67.55 | 88.44 / 54.01 | 94.24 / 7.14 |

- Both rates are lower than in the paper in every window, by 8 to 15 points (PR) and 2 to 14 points (RR) with the released code. The variants only exchange one rate for the other. "Close" was defined beforehand as within 5 points for both; no window meets it.
- The method does detect moving objects: with the released code 93 to 97 % of the single dynamic points are removed, but also more than half of the static ones. The map rates are different because one remaining point is enough to fill a voxel.
- The second decision for undetermined points changes PR by -0.3 to 0 and RR by 0 to +1.3 points (released code). Tables VI and VII give up to +1.0 and +1.8.
- Why the rates differ from the paper is open: the authors' settings for KITTI, their odometry and the way they built the map are not known.
- "No removal" is not 100 % because the range image keeps one point per cell. The column belongs to the first two variants; with line numbers from the point order PR is 94 to 98 and RR 1 to 3.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ZikangYuan__dynamic_lio.git
cd ZikangYuan__dynamic_lio
docker build -t osrr/zikangyuan__dynamic_lio:demo .
python3 docker/fetch_data.py <data>       # 7.9 GB, can be resumed
mkdir -p <out>
docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out osrr/zikangyuan__dynamic_lio:demo
```

`<data>` and `<out>` are absolute paths. The run took 47 minutes here and ends with `RESULT: FAIL` (exit code 1). Useful options:

- `-e NODE=lio_deskew_keep` (or `lio_deskew`, `lio_paper`): a changed node.
- `-e SEQUENCES=utbm_3`: one sequence, 7 to 8 minutes. `-e SEQUENCES=kitti`: only the KITTI windows.
- `-e LOOP=1`: with loop closure, in real time.

## Limitations / notes

- **The decisive test is still open: Urban-Nav TST with the released config** (paper: 3.90 m with loop closure). A download of 11 GB was planned for it, and a criterion was written, but the data could not be fetched and nothing was run. The bag has 35.2 GB, and its LiDAR messages lie in 7848 separate places. Dropbox answers HTTP 403 after 1 to 3 range requests per resolved link, also with one connection; the attempt got 1791 refusals and never got past the index. Reading only the LiDAR topic would also take 12.26 GB with whole chunks. The clean way is the whole bag. The lost compensation is in the code for every dataset, but its effect there was not measured.
- Did the authors use another version of the code for the paper, or another UTBM config? This is not known.
- Other thresholds in the code also differ from the paper: ground share 0.1 instead of 0.3, and 5 sweeps out of view instead of 10. These were not varied.
- `groundRemoval()` reads the `int8` image `ground_mat` as `float`, partly past its end. No crash was seen. It only decides values of `label_mat` that nothing uses later (`labelComponents()` is never called), so it has no effect on the results.
- Not tested: NCLT, ULHK, the other systems, and the run times (Tables IX to XII), because the machine was shared (load 2 to 34 on 8 threads).
- `docker/fetch_data.py`: the KITTI part ran here. For UTBM, whose bags were already there, one block of each bag and the ground truth files were fetched and compared.

**Time:** 205 minutes by the clock, without two pauses and without the wait for the failed download.

## Test of this branch

2026-12-26, on a second computer (at most 3 CPU cores, shared), with an image built from a fresh clone of this branch in 9 minutes. The upstream commit is the same, still the head of `main`. The three UTBM bags have the sizes and the ground truth files of `docker/fetch_data.py`.

**Changes against the tested setup above:** the default demo and the default download leave out the SemanticKITTI windows (`SEQUENCES=kitti` still runs them), and `evaluate.py` prints which node ran and that the UTBM config is ours. The nodes are the same.

Default command, 24 minutes, exit code 1:

```
[demo] node lio_optimization, as released; the UTBM config is not from the authors (docker/config/utbm.yaml)
[demo] utbm_1: ATE 8.84 m, paper 13.92, limit 17.40: ok
[demo] utbm_1: 9221 poses for 9259 scans (99.6%), 3031 scored, largest gap 0.11 s; horizontal ATE 7.19 m
[demo] utbm_2: ATE 16.90 m, paper 16.09, limit 20.11: ok
[demo] utbm_2: 9552 poses for 9590 scans (99.6%), 3073 scored, largest gap 0.11 s; horizontal ATE 11.07 m
[demo] utbm_3: ATE 76.68 m, paper 9.10, limit 11.38: NOT MET
[demo] utbm_3: 7149 poses for 7188 scans (99.5%), 2333 scored, largest gap 0.11 s; horizontal ATE 76.67 m
[demo] RESULT: FAIL
```

All runs of this test, ATE in m. "Slow start": the container had 0.7 CPU cores for the first 20 s, then 3.

| | utbm_1 | utbm_1, slow start | utbm_2 | utbm_3 |
|---|---|---|---|---|
| paper, Table V | 13.92 | | 16.09 | 9.10 |
| released node | 8.84, 8.84 (at 1x) | 345.12 | 16.90 | 76.68, 76.68 (at 1x) |
| `lio_deskew` | 11.72, 11.72 | 114.86 | 16.41 | 12.23 |
| `lio_paper` | | | | 12.32 |
| `lio_deskew_keep` | 11.42 | 10.92 | 21.06 | 9.18 |

- **Why the runs differ.** `standardCloudHandler()` takes the fine down-sampling while `index_frame`, the number of sweeps already *processed*, is below 20. If the node is late, more of the queued sweeps are down-sampled finely. With the slow start the poses are equal up to line 24 of `pose.txt` and differ from line 25 on, and the ATE of the released node goes from 8.84 to 345.12 m, the same value as in the first test. A test node that counts the *received* sweeps instead gave the same first 300 poses with the normal and with the slow start. It is no correction, because it also counts the sweeps of the static initialisation. SR-LIO does the down-sampling in `buildFrame()`, where the order is fixed; this was not tried here.
- With the dynamic points kept, the timing changes little (11.42 and 10.92 m). With the removal on, it decides between about 10 m and over 100 m on utbm_1.
- **The lost transform is visible while the car stands still.** `extrinsic_t` is (-0.5, 1.4, 1.5) m, and the released node jumps to (0.49, -1.40, -1.51) m with the second sweep. `lio_deskew` stays within 3 cm of the origin.
- **Tilt of the LiDAR** against the road, plane fits on seven scans of utbm_3 with a separate script: 2.7 to 4.7 degrees. The paper asks to correct such a tilt first; `sensor_mount_angle` is fixed at 0 in the code and our config does not correct it.
- **Point times.** The Velodyne converter of Noetic prints that it has no sensor model, and gives no point times. The node then computes them from the azimuth. The README mentions the same case (the warning about the field `time`).
- SemanticKITTI, released code (scans and labels already there): the PR and RR of all five windows are equal to the table above in both decimals.
- Not repeated: the other KITTI variants, the loop closure, the 5 degrees alone.
