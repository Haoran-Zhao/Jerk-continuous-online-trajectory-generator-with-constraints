# Jerk-continuous online trajectory generator (sinusoidal-jerk OTG, IROS 2022)
# ROS 1 Melodic + Gazebo 9 + MoveIt + (modified) moveit_servo + UR3, as in the upstream README.
#
# Build:   docker build -t osrr/haoran-zhao__jerk-continuous-online-trajectory-generator-with-constraints:demo .
#
# Run the full headless demo (stage 1: standalone OTG validation on random arbitrary
# initial states; stage 2: Gazebo UR3 + MoveIt + servo + robot_controller driving the
# end effector with the OTG), prints "[demo] RESULT: PASS|FAIL":
#          docker run --rm --name osrr_jerkotg -e ROS_MASTER_URI=http://localhost:11353 \
#              osrr/haoran-zhao__jerk-continuous-online-trajectory-generator-with-constraints:demo
#
# Only the standalone OTG test (no ROS):
#          docker run --rm osrr/haoran-zhao__...:demo /ws/docker_demo/run_demo.bash otg
#          docker run --rm osrr/haoran-zhao__...:demo /ws/docker_demo/otg_demo 500   # N random cases
#
# Interactive (upstream, needs X11): start_simulation_ur3.sh / start_servo.sh from /ws.

FROM osrf/ros:melodic-desktop-full-bionic

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# ROS apt key in the base image has expired (2025); refresh it.
RUN rm -f /etc/apt/sources.list.d/ros1-latest.list /usr/share/keyrings/ros1-latest-archive-keyring.gpg \
 && apt-get update || true; \
    apt-get install -y --no-install-recommends curl ca-certificates gnupg \
 && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg \
 && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu bionic main" > /etc/apt/sources.list.d/ros1-latest.list \
 && apt-get update && apt-get install -y --no-install-recommends \
      python-catkin-tools git cmake build-essential libeigen3-dev \
      ros-melodic-moveit ros-melodic-ros-control ros-melodic-ros-controllers \
      ros-melodic-gazebo-ros-control ros-melodic-gazebo-ros-pkgs \
      ros-melodic-control-toolbox ros-melodic-kdl-parser \
      libignition-transport4-dev libignition-msgs-dev \
      psmisc lsof \
 && rm -rf /var/lib/apt/lists/*

# Ruckig (third-party OTG, linked by robot_controller); version of the repo's era (early 2022).
ARG RUCKIG_VERSION=v0.6.3
RUN git clone --depth 1 --branch ${RUCKIG_VERSION} https://github.com/pantor/ruckig.git /opt/ruckig \
 && mkdir /opt/ruckig/build && cd /opt/ruckig/build \
 && cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF \
 && make -j8 install && ldconfig

COPY ROS /ws/src/jerk_otg/ROS
RUN source /opt/ros/melodic/setup.bash && cd /ws && apt-get update \
 && (rosdep update --include-eol-distros && rosdep install --from-paths src --ignore-src -r -y \
       --skip-keys "spacenav_node joy_teleop moveit_resources_panda_moveit_config" || true) \
 && rm -rf /var/lib/apt/lists/* \
 && catkin config --extend /opt/ros/melodic --cmake-args -DCMAKE_BUILD_TYPE=Release \
 && catkin build -j8 --no-status --summarize

# Standalone OTG validation harness (compiled against the upstream OTG sources, plus Ruckig as reference).
COPY docker /ws/docker_demo
RUN g++ -O2 -std=c++17 -I/ws/src/jerk_otg/ROS/robot_controller/src/OTG -I/usr/include/eigen3 \
      /ws/docker_demo/otg_demo.cpp /ws/src/jerk_otg/ROS/robot_controller/src/OTG/*.cpp \
      -lruckig -o /ws/docker_demo/otg_demo \
 && chmod +x /ws/docker_demo/*.bash

WORKDIR /ws
ENV ROS_MASTER_URI=http://localhost:11353
CMD ["/ws/docker_demo/run_demo.bash"]
