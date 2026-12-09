# CLAUDE.md

## What this is

`skimap_ros` is the ROS 1 package of **SkiMap** (De Gregorio & Di Stefano, "SkiMap: An efficient
mapping framework for robot navigation", ICRA 2017, arXiv 1704.05832). SkiMap is a header-only
3D/2.5D/2D mapping data structure: a tree of SkipLists (x -> y -> z), with voxels as the leaves.
It supports parallel (OpenMP) integration, a full-map visit, a fast "2D query" (ground-projected
tiles from the x/y levels only) and range/radius search.

## Layout

- `include/skimap/` - the library (header only). `SkiMap.hpp` (adds 2D tiles) derives from
  `SkipListMapV2.hpp` (integrateVoxel, fetchVoxels, radiusSearch, batch integration);
  `SkipList.hpp` is the concurrent skip list; `voxels/` holds the voxel payloads
  (`VoxelDataRGBW`, `VoxelDataOccupancy`, ...).
- `src/nodes/skimap_live.cpp` - ROS node: synchronised RGB + depth topics, camera pose from TF
  (`base_frame_name` -> `camera_frame_name`), integrates each frame and publishes
  `visualization_msgs/Marker` topics `~live_map` (3D voxels), `~live_map_2d` (tiles), `~live_cloud`.
  Prints `Time for Integration: X ms` per frame.
- `src/nodes/skimap_map_service.cpp` + `srv/SkimapIntegrationService.srv` +
  `include/skimap_ros/SkiMapServiceClient.hpp` - map as a ROS service (used with ORB-SLAM2).
- `src/nodes/tutorials/integration_of_random_points.cpp` - ROS-free tutorial.
- `src/slamdunk*`, `src/nodes/slamdunk_tracker.cpp` - SlamDunk tracker, off by default
  (`BUILD_SLAMDUNK`), needs g2o/FLANN/SiftGPU.
- `src/nodes/experiments/` - the authors' random-point benchmarks (commented out in CMake; need
  ANN) and python/MATLAB plotting scripts with their CSV results.
- `launch/skimap/skimap_live.launch` (with RViz, xtion topics, odom frame) and
  `skimap_map_service.launch`.

## Build

catkin package (ROS 1). Deps: OpenMP, Eigen3, OpenCV (README says 2.4; builds unchanged with
Kinetic's OpenCV 3.3.1), Boost, cv_bridge, pcl_ros, tf, tf_conversions. `catkin_make` in a
workspace; C++14.

## Docker (replication)

- `Dockerfile` (root): `ros:kinetic-perception` + `ros-kinetic-octomap`; builds the package
  unmodified with `catkin_make -j3`, and `docker/bench/` (standalone benchmark).
- `docker/run_demo.sh` (default CMD): roscore on port 11300+ROS_DOMAIN_ID, `skimap_live`
  via `docker/skimap_live_headless.launch` (upstream launch without RViz, TUM intrinsics), fed by
  `docker/tum_player.py` (TUM RGB-D frames -> `/xtion/rgb|depth/image_raw`, TF
  `odom -> xtion_rgb_optical_frame` from ground truth), then `skimap_bench`. Ends with
  `[demo] RESULT: PASS|FAIL`.
- `docker/bench/skimap_bench.cpp`: Figs. 7-10 of the paper on a TUM sequence - per-frame
  integration time (SkiMap OpenMP, SkiMap 1 thread, OctoMap `updateNode` per point) at 0.05/0.1/0.2 m,
  full visit (3D) and 2D query, radius search vs OctoMap bbx iterator and PCL kd-tree.
- `docker/fetch_tum.sh <dest> [sequence]`: downloads a TUM sequence (default
  freiburg3_long_office_household, 1.48 GB).
- The README sample bag `tiago_lar.bag` (Google Drive) returns 404.

```
docker build -t osrr/m4nh__skimap_ros:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=425 -v <data>:/data osrr/m4nh__skimap_ros:demo
```
