# syntax=docker/dockerfile:1
#
# Livox Mid-360 ROS 2 driver. Multi-arch: the ros:<distro> base images exist for linux/amd64 and
# linux/arm64, so the same file builds the x86 image and the Jetson (arm64) image. No CUDA needed.
# Build context is the repository root, see docker/build.sh and docker/compose.yaml.

ARG ROS_DISTRO=humble

# ---------------------------------------------------------------------------------------------
FROM ros:${ROS_DISTRO}-ros-base AS build
ARG ROS_DISTRO
# Livox-SDK2 is not part of this repo: fetched from our fork at a pinned commit, for reproducible
# images (60b3d0f = upstream Mid-360L support + C-API-only exports, fixing the crash at exit). Bump
# the ref to pick up fork changes, or build with
# --build-arg LIVOX_SDK2_REF=master to follow the branch.
ARG LIVOX_SDK2_REPO=https://github.com/leonardonels/LIVOX-SDK2.git
ARG LIVOX_SDK2_REF=60b3d0f23c27c64548ade8b6ff3215617eb4d768

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
WORKDIR /opt/livox_ws

RUN git clone --filter=blob:none "${LIVOX_SDK2_REPO}" src/LIVOX-SDK2 \
 && git -C src/LIVOX-SDK2 checkout --quiet "${LIVOX_SDK2_REF}"

# Dependencies first (only package.xml), so code changes don't re-run apt. ros-base already has
# everything, so apt (and the Ubuntu mirrors, which can hang) is only touched if rosdep finds a
# missing dependency; apt then gives up on unreachable mirrors instead of hanging.
COPY package.xml src/livox_mid360_driver/package.xml
RUN ROSDEP_ARGS=(--from-paths src --ignore-src --rosdistro "${ROS_DISTRO}" \
                 --skip-keys "livox_sdk2 ament_lint_auto ament_lint_common") \
 && rosdep update --rosdistro "${ROS_DISTRO}" \
 && if rosdep check "${ROSDEP_ARGS[@]}"; then echo "all dependencies in the base image"; else \
      apt-get -o Acquire::Retries=3 -o Acquire::http::Timeout=30 update \
      && rosdep install -y "${ROSDEP_ARGS[@]}" \
      && rm -rf /var/lib/apt/lists/*; fi

COPY . src/livox_mid360_driver
RUN source "/opt/ros/${ROS_DISTRO}/setup.bash" \
 && colcon build --merge-install --event-handlers console_cohesion+ \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

# ---------------------------------------------------------------------------------------------
FROM ros:${ROS_DISTRO}-ros-core AS runtime
ARG ROS_DISTRO
ENV ROS_DISTRO=${ROS_DISTRO}
# Links the ghcr.io package to its repository (README, permissions) on GitHub.
LABEL org.opencontainers.image.source="https://github.com/leonardonels/LIVOX_MID360_ROS2_DRIVER" \
      org.opencontainers.image.description="Livox Mid-360 ROS 2 driver (amd64, arm64/Jetson)" \
      org.opencontainers.image.licenses="MIT"

COPY --from=build /opt/livox_ws/install /opt/livox_ws/install
COPY docker/fastdds_udp.xml /etc/livox/fastdds_udp.xml
COPY docker/entrypoint.sh /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "livox_mid360_driver", "driver_launch.py"]
