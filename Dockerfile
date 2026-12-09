# SkiMap (ICRA 2017) - skimap_ros on ROS Kinetic, headless demo + SkiMap/OctoMap benchmark.
#
# Build:
#   docker build -t osrr/m4nh__skimap_ros:demo .
#
# Data: a TUM RGB-D sequence with ground truth (default freiburg3_long_office_household,
# 1.48 GB, used in the paper). Fetch once on the host (or let the demo download it into /data):
#   docker run --rm -v <data>:/data osrr/m4nh__skimap_ros:demo /catkin_ws/src/skimap_ros/docker/fetch_tum.sh /data
#
# Run the demo (skimap_live node fed with TUM frames over ROS, then the Fig. 7-10 benchmark):
#   docker run --rm --cpus=3 -e OMP_NUM_THREADS=3 -e ROS_DOMAIN_ID=425 -v <data>:/data osrr/m4nh__skimap_ros:demo
# Options (env): BENCH_STEP=5 (use every 5th frame), BENCH_FRAMES=0 (all), SKIP_ROS=1, SKIP_BENCH=1,
#   -v <out>:/out to keep bench.csv (per-frame integration times).
# Other entry points:
#   rosrun skimap_ros integration_of_random_points        # upstream tutorial (no ROS master needed)
#   /catkin_ws/build_bench/skimap_bench <tum_dir> [step] [max_frames] [max_depth] [csv]
#
# ROS master runs on port 11300+ROS_DOMAIN_ID inside the container. The sample bag of the
# README (tiago_lar.bag, Google Drive) no longer exists (404), so TUM data is used instead.
FROM ros:kinetic-perception

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-kinetic-octomap ros-kinetic-pcl-ros ros-kinetic-tf-conversions \
        ros-kinetic-image-transport ros-kinetic-cv-bridge libeigen3-dev \
        curl ca-certificates python-numpy \
    && rm -rf /var/lib/apt/lists/*

COPY . /catkin_ws/src/skimap_ros
WORKDIR /catkin_ws
RUN . /opt/ros/kinetic/setup.sh && \
    catkin_make -DCMAKE_BUILD_TYPE=Release -j3 2>&1 | tail -40 && \
    test -x devel/lib/skimap_ros/skimap_live
RUN . /opt/ros/kinetic/setup.sh && mkdir build_bench && cd build_bench && \
    cmake ../src/skimap_ros/docker/bench -DSKIMAP_INCLUDE=/catkin_ws/src/skimap_ros/include && \
    make -j3 && test -x skimap_bench

ENV OMP_NUM_THREADS=3
CMD ["/catkin_ws/src/skimap_ros/docker/run_demo.sh"]
