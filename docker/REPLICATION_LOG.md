---
venue: ICRA
year: 2017
repo: m4nh__skimap_ros
url: https://github.com/m4nh/skimap_ros
commit: 9e2ce55
paper: "SkiMap: An efficient mapping framework for robot navigation"
languages: C++, Python
ros: ROS 1 Kinetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/skimap_live_headless.launch, docker/tum_player.py, docker/fetch_tum.sh, docker/bench/skimap_bench.cpp, docker/bench/CMakeLists.txt
base_image: ros:kinetic-perception
gpu_required: "no"
data: downloaded TUM RGB-D freiburg3_long_office_household (1.48 GB); README sample tiago_lar.bag is gone (Google Drive 404)
demo: skimap_live node fed with 60 TUM frames over ROS (headless), then a SkiMap vs OctoMap/PCL kd-tree/PCL octree benchmark on 501 frames (paper Figs. 7-10)
run_command: docker build -t osrr/m4nh__skimap_ros:demo . && docker run --rm --cpus=3 -e ROS_DOMAIN_ID=425 -v <data>:/data osrr/m4nh__skimap_ros:demo
result: partial
result_detail: "builds unmodified; skimap_live maps 60 TUM frames (18181 voxels, 3844 2D tiles); fr3 long_office 0.05 m: integration SkiMap 5.9 ms (3 threads) / 10.9 ms (1 thread) vs OctoMap 8.8 ms; 2D query 4.8 ms vs 10.6 ms full visit; but full 3D visit (25.5 vs 10.6 ms) and radius search (22.6 vs OctoMap 10.9 / PCL octree 18.2 ms) are slower than the Octree, unlike Figs. 8 and 10"
fixes: none to upstream code (builds as is on Kinetic with OpenCV 3.3.1); sample bag replaced by a TUM player node publishing the same topics/TF; headless launch without RViz with TUM intrinsics; benchmark program written (the paper's dataset benchmark code is not in the repo)
image_size: 2.19 GB
build_minutes: 2
work_minutes: 40
date: "2026-12-09"
---

## Summary

SkiMap is a header-only mapping data structure (tree of SkipLists) wrapped in a ROS 1 package.
The package builds **without any change** on `ros:kinetic-perception` (Ubuntu 16.04, gcc 5.4,
OpenCV 3.3.1; the README asks for OpenCV 2.4, but only core/imgproc are used). The README sample bag
`tiago_lar.bag` cannot be downloaded any more (Google Drive returns 404). So the headless demo plays
a public TUM RGB-D sequence, used in the paper, into the upstream `skimap_live` node. It sends the same
topic names and an `odom -> xtion_rgb_optical_frame` TF taken from ground truth. The node builds a
3D map (18181 voxels) and a 2D map (3844 tiles) from 60 frames.

The repository does not include the code for the paper's dataset benchmarks (Figs. 7-10). It only has
random-point experiments that are commented out in CMake and need ANN. I wrote a benchmark
(`docker/bench/skimap_bench.cpp`) that runs the same four measurements on
`rgbd_dataset_freiburg3_long_office_household`, one of the paper's sequences. The measurements are
integration, full visit, 2D query and radius search, for SkiMap, OctoMap 1.8 (apt), a PCL kd-tree
and a PCL octree.

- **Integration (Fig. 7):** with OpenMP, SkiMap is faster than OctoMap, about 1.5x at 0.05 m. Single-threaded,
  it is slower at 0.05 m and about the same at 0.1/0.2 m.
- **2D query (Fig. 9):** it is fast, as the paper claims: 4.8 ms against 25.5 ms for the SkiMap 3D visit and
  10.6 ms for the OctoMap visit.
- **Full visit (Fig. 8) and radius search (Fig. 10):** both are slower than OctoMap here (2.4x and 2.1x slower),
  even though SkiMap uses 3 threads and OctoMap 1. The paper says SkiMap wins both.

Result: **partial**.

## Repository

- `include/skimap/*.hpp`: the library (`SkiMap.hpp` -> `SkipListMapV2.hpp` -> `SkipList.hpp`).
- `src/nodes/skimap_live.cpp`: RGB-D + TF live mapping node. `skimap_map_service.cpp`: map as a
  service. `tutorials/integration_of_random_points.cpp`: ROS-free tutorial.
- `src/slamdunk*`: the SlamDunk tracker, off by default (`BUILD_SLAMDUNK=OFF`; needs g2o and SiftGPU).
- `src/nodes/experiments/`: the authors' random-point benchmarks (not built; need ANN) and plot scripts
  with CSVs. There is no code for the TUM, Freiburg Campus or New College experiments of the paper.
- No Dockerfile, no tests, and the package.xml lists only cv_bridge and message_generation (pcl_ros, tf,
  image_transport and others are missing).

## Steps

1. Read the README, CMakeLists, `skimap_live.cpp` and the SkiMap headers, and the paper (arXiv
   1704.05832). The figures are plots, so I read approximate values for fr3_long_office from Figs. 7-10.
2. Tried to download the sample bag with gdown: `Cannot retrieve the public link of the file`. Both
   `drive.google.com/uc?export=download&id=0B02158j5inr3Tm9nQjhIQ3Fua3c` and `/file/d/<id>/view` return
   **HTTP 404**. The bag is gone.
3. Downloaded the TUM `freiburg3_long_office_household` sequence (1.48 GB, about 9 min).
4. Wrote a `Dockerfile` on `ros:kinetic-perception` that adds `ros-kinetic-octomap` and `ros-kinetic-pcl-ros`, then
   `catkin_make -j3`. The apt key of the kinetic image still works. The upstream package built at the
   first attempt, with no warnings that matter: `skimap_live`, `skimap_map_service` and
   `integration_of_random_points` were all linked. Build time was about 1 min, with apt layers partly cached.
5. Ran the upstream tutorial `integration_of_random_points`: it integrates batches of random points and
   prints a growing voxel count (`Map voxels: 13655545` ...). It works.
6. ROS demo: `docker/skimap_live_headless.launch` is the upstream `skimap_live.launch` without RViz, with
   TUM fr3 intrinsics. `docker/tum_player.py` publishes `/xtion/rgb/image_raw` (bgr8),
   `/xtion/depth/image_raw` (16UC1 mm, converted from TUM's 5000/m) and the ground-truth TF. It also counts the
   `/skimap_live/live_map` and `live_map_2d` markers. roscore runs on port 11725 (11300+ROS_DOMAIN_ID).
   This worked at the first run.
7. Benchmark `docker/bench/skimap_bench.cpp` (built in the image as `/catkin_ws/build_bench/skimap_bench`):
   - Uses every 5th frame (501 frames), all valid depth pixels up to 8 m (254.6k points per frame on
     average), and ground-truth poses.
   - For each resolution (0.05/0.1/0.2 m) it times SkiMap `integrateVoxel` with an OpenMP parallel for
     (3 threads, `enableConcurrencyAccess`), SkiMap single-threaded (as `skimap_live` does) and OctoMap
     `OcTree::updateNode(point, true)` per point (endpoints only, no ray casting). Ray casting would be
     orders of magnitude slower than the paper's 25 ms, so the paper's "Octree" cannot have used it.
   - It then times the full visit (`fetchVoxels` vs OctoMap leaf iterator), the 2D query (`fetchTiles`),
     and radius search around the map centroid for radii 1-20 m. The radius search is timed for SkiMap
     `radiusSearch` (parallel), the OctoMap bbx leaf iterator plus a distance check, a PCL `KdTreeFLANN` and
     a PCL `OctreePointCloudSearch` (the octree that the authors' own `octree_test.cpp` uses). Both PCL
     structures are built on the voxel centres, and their build time is excluded, as in the paper.
   - Every timing is the median of 5. A consistency check confirms that the OpenMP and the single-thread
     maps have the same voxels.
8. Added the PCL octree column after the first run, rebuilt, and ran the full demo again (final numbers below).
   The first run and a repeat run without ROS gave the same numbers within 2-3%.

## Result

Host load during the final run: `load average: 1.26` at the start and `1.32` at the end (other replications
were running in parallel on this host). The container was limited with `--cpus=3` and `OMP_NUM_THREADS=3`. The paper
used a 5th-generation Core i7.

```
[player] frames sent: 60, map messages received: 60, last 3D map voxels: 18181, last 2D map tiles: 3844
[player] OK
[ INFO] ...: Time for Integration: 11.573000 ms        (skimap_live, 3 m depth cap, single thread)
[ INFO] ...: Time for Integration: 21.475000 ms
[demo] skimap_live integrated 60 frames
[bench] integrated 501 frames, 127556042 points (254603 per frame)
[bench] FIG7 mean integration time per frame [ms]
res    SkiMap(omp)  SkiMap(1 thread)  OctoMap
0.05         5.89             10.92      8.79
0.10         6.10              8.64      7.80
0.20         6.76              7.77      7.78
[bench] FIG8/9 visit whole map (3D) and 2D query, median of 5 [ms]
res    voxels(ski) leaves(oct) SkiMap3D  SkiMap2D  OctoMap3D/2D tiles(ski)
0.05       423484     306683     25.53      4.76        10.61      48235
0.10        85786      55595      3.79      0.88         1.84      13277
0.20        16484      11297      0.45      0.09         0.24       3625
[bench] FIG10 radius search (res 0.05), median of 5 [ms]
radius  SkiMap(n)  OctoMap(n)  kdtree(n)   SkiMap_ms OctoMap_ms kdtree_ms PCLoctree(n) PCLoctree_ms
   1.0       5489        2262       5057        0.24       0.12      0.27         5057         0.25
   4.0     139676       76741     137010       10.19       4.85      8.02       137010         6.15
  10.0     423484      306683     423484       22.59      10.89     26.66       423484        18.21
  20.0     423484      306683     423484       22.57      10.86     26.69       423484        18.18
[bench] consistency (omp map == 1-thread map, non-empty): OK
[demo] RESULT: PASS
```

Comparison with the paper, fr3_long_office_household. Paper values are read approximately from the plots.

| Measurement (0.05 m) | Paper SkiMap | Paper Octree | Paper kd-tree | Ours SkiMap | Ours OctoMap | Ours kd-tree / PCL octree |
|---|---|---|---|---|---|---|
| Integration per frame (Fig. 7) | ~12-15 ms | ~25 ms | - | 5.9 ms (3 thr) / 10.9 ms (1 thr) | 8.8 ms | - |
| Integration at 0.1 / 0.2 m | ~11 / ~9 ms | ~24 ms | - | 6.1 / 6.8 ms (3 thr); 8.6 / 7.8 ms (1 thr) | 7.8 / 7.8 ms | - |
| Visit whole map, end (Fig. 8) | ~35 ms | ~55 ms | - | 25.5 ms | 10.6 ms | - |
| 2D map (Fig. 9) | ~3-4 ms | ~55 ms (= 3D visit) | - | 4.8 ms | 10.6 ms | - |
| Radius search, 20 m (Fig. 10) | ~12 ms | ~24 ms | ~16 ms | 22.6 ms | 10.9 ms | 26.7 / 18.2 ms |

- Fig. 7 claim ("SkiMap almost always more efficient than the Octree" at integration): **reproduced
  only with OpenMP**. Single-threaded, SkiMap is 24% slower than OctoMap at 0.05 m and the same at 0.2 m.
  In the paper SkiMap gets faster at coarser resolutions (13 -> 9 ms). Here the opposite happens with 3 threads
  (5.9 -> 6.8 ms), probably because of more lock contention on fewer x-nodes.
- Fig. 8 claim (faster full visit): **not reproduced**. OctoMap visits its map 2.4x faster. Part of this is
  OctoMap pruning (306k leaves vs 423k voxels), but even per element OctoMap is faster (35 ns vs 60 ns), and
  SkiMap's visit is OpenMP-parallel.
- Fig. 9 claim (2D query much faster than projecting the 3D map): **reproduced**. The 2D query takes 4.8 ms,
  against 25.5 ms for the SkiMap 3D visit and 10.6 ms for the OctoMap visit.
- Fig. 10 claim (radius search beats Octree and kd-tree on all datasets): **partly**. SkiMap beats the PCL
  kd-tree (22.6 vs 26.7 ms), but it is slower than the PCL octree (18.2 ms) and the OctoMap bbx iterator
  (10.9 ms).
- Absolute times are lower than in the paper on this newer CPU, but the relative ordering changes for
  visit and radius search.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/m4nh__skimap_ros.git
cd m4nh__skimap_ros
docker build -t osrr/m4nh__skimap_ros:demo .
# fetch the TUM sequence once (1.48 GB) into <data>
docker run --rm -v <data>:/data osrr/m4nh__skimap_ros:demo /catkin_ws/src/skimap_ros/docker/fetch_tum.sh /data
# demo: skimap_live over ROS + Figs. 7-10 benchmark; ends with [demo] RESULT: PASS
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=425 -v <data>:/data -v <out>:/out osrr/m4nh__skimap_ros:demo
```

Options: `-e SKIP_ROS=1`, `-e SKIP_BENCH=1`, `-e BENCH_STEP=5`, `-e BENCH_FRAMES=100`,
`-e OMP_NUM_THREADS=1`. `<out>/bench.csv` holds the per-frame integration times. The full run takes
about 1.5 min.

## Comparison with Try to Start It! (2018)

In the 2018 study (ref. [19]), skimap_ros was in the "partial documentation" group (Fig. 5): the
dependencies are listed without installation instructions, and the ROS and Ubuntu versions are not given.
It was one of the 5 partially documented repositories that got a **working image** (Table IV, base
`nvidia/opengl:1.0-glvnd-devel-ubuntu16.04`, i.e. Kinetic era). Fig. 6b shows RViz running
`skimap_live` with the tiago bag.

- **Still the same:** the documentation is unchanged (commit 9e2ce55; no OS/ROS version, OpenCV 2.4
  stated while Kinetic ships 3.3, incomplete package.xml). The code still builds on Ubuntu 16.04/Kinetic
  with no patches, as in 2018.
- **New problem:** the README's sample bag `tiago_lar.bag` (old-style `0B...` Google Drive link) now returns
  404. The demo the 2018 study ran (Fig. 6b) can no longer be reproduced as documented. The workaround is a
  public TUM sequence played by a small node.
- **Not available then or now:** the code and data for the paper's quantitative evaluation (Figs. 7-10, Table
  II). The 2018 study only checked that the code runs. Here the timing claims were checked and only some of
  them hold.
- **Base image:** OpenGL was needed in 2018 for RViz. A headless `ros:kinetic-perception` is enough now, and
  the EOL Kinetic apt repository and key still work.

## Limitations / notes

- I could not check the README's own demo (tiago bag + RViz, odometry poses) because the bag is gone. The
  TUM-based demo uses the same node and the same topic and frame names.
- The paper's exact benchmark protocol is unknown: which frames, depth cap, octree API, thread count and
  radius-search centre. My choices are listed in Steps. The OctoMap "integration" is endpoint updates
  only (no free-space ray casting), which matches the scale of the paper's numbers.
- Only one of the three RGB-D sequences was used, to keep downloads moderate (fr2_large_with_loop is 2.85 GB,
  fr2_pioneer_slam 1.6 GB). The laser datasets (Freiburg Campus 360, New College) and the Table II
  memory comparison were not attempted.
- SkiMap's `radiusSearch` returns slightly more voxels than the exact kd-tree (5489 vs 5057 at r = 1 m),
  because the radius is quantised to voxel indices and the comparison is against index coordinates.
- SlamDunk (`BUILD_SLAMDUNK`) and the experiment programs (need ANN) were not built.
- CPU only. 3 cores. The host had other jobs running (load about 1.3 during the final run).
