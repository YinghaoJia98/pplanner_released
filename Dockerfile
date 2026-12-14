# pplanner (RAL 2024, "Portable Planner for Enhancing Ground Robots Exploration
# Performance in Unstructured Environments") -- headless ROS Noetic demo.
#
# Builds the pplanner node together with its message package (pplanner_msgs,
# pinned commit) and runs a self-terminating exploration demo: a small 2-D
# kinematic simulator (docker/demo/toy_sim.py) replaces Gazebo +
# elevation_mapping_cupy, publishing a robot-centred 6 m x 6 m grid_map with
# elevation / traversability / step / variance layers of a synthetic world and
# the world->base_link TF, and integrating the planner's cmd_vel. The demo calls
# the planner's start_to_explore service and reports explored area, distance
# travelled and collisions, ending with "[demo] RESULT: PASS|FAIL".
#
# Build (CPU only, at most 3 parallel jobs):
#   docker build --progress=plain -t osrr/yinghaojia98__pplanner_released:demo .
# Run:
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
#     --name osrr_pplanner osrr/yinghaojia98__pplanner_released:demo
# Options (environment variables): DEMO_DURATION (s, default 240),
#   DEMO_OUTPUT_DIR (directory for the trajectory CSV / summary, default a
#   temporary directory), DEMO_MIN_AREA (m^2 of newly observed area required, default 60).
FROM ros:noetic-ros-base-focal

ARG PPLANNER_MSGS_COMMIT=5af1c745e6f5934bf1fa755d3fcd2f60c8a4d6f8
ENV DEBIAN_FRONTEND=noninteractive \
    MAKEFLAGS=-j3

RUN apt-get update && apt-get install -y --no-install-recommends \
      git \
      python3-catkin-tools \
      python3-numpy \
      ros-noetic-grid-map-core \
      ros-noetic-grid-map-msgs \
      ros-noetic-grid-map-ros \
      ros-noetic-pcl-ros \
      ros-noetic-tf \
      ros-noetic-tf2-ros \
      ros-noetic-visualization-msgs \
      ros-noetic-std-srvs \
      libeigen3-dev \
      libboost-all-dev \
    && rm -rf /var/lib/apt/lists/*

RUN useradd -m -s /bin/bash demo
WORKDIR /home/demo/pplanner_ws
RUN mkdir -p src \
    && git clone https://github.com/YinghaoJia98/pplanner_msgs.git src/pplanner_msgs \
    && git -C src/pplanner_msgs checkout ${PPLANNER_MSGS_COMMIT}
COPY . src/pplanner
RUN . /opt/ros/noetic/setup.sh \
    && catkin config --extend /opt/ros/noetic \
    && catkin build --no-status -j3 -p 1 \
    && chown -R demo:demo /home/demo

COPY docker/demo/run_demo.bash /usr/local/bin/run_demo.bash
COPY docker/demo/toy_sim.py /usr/local/bin/toy_sim.py
RUN chmod 755 /usr/local/bin/run_demo.bash /usr/local/bin/toy_sim.py

USER demo
CMD ["/usr/local/bin/run_demo.bash"]
