# Group image (ROS 2 Jazzy).
# When the teaching staff's base image is published in the common repository, just swap BASE_IMAGE:
#   docker compose build --build-arg BASE_IMAGE=<base-image-from-the-common-repo>
ARG BASE_IMAGE=ros:jazzy-ros-base
FROM ${BASE_IMAGE}

SHELL ["/bin/bash", "-c"]

# Everything the app needs is installed here. If it is not in the Dockerfile, it does not exist.
RUN apt-get update && apt-get install -y --no-install-recommends \
        git \
        python3-rosdep \
        ros-jazzy-rosbag2-storage-mcap \
        ros-jazzy-foxglove-bridge \
        ros-jazzy-rviz2 \
        ros-jazzy-diagnostic-updater \
        python3-numpy \
        python3-pytest \
    && rm -rf /var/lib/apt/lists/*

# ROS 2 workspace: the shared package (va_planeamento) and the group's package (va_gNN).
# /ws/src is also the tree the CI tests (`pytest -q /ws/src`): it must contain
# ONLY our own packages. Third-party sources go to /ws/driver_src (below),
# otherwise their own test files get collected and break CI.
WORKDIR /ws
COPY src/ src/
RUN source /opt/ros/jazzy/setup.bash && colcon build

# ------------------------------------------------------------------------
# LD-MRS driver stack (frozen 2026-12-03)
#
# sick_scan_xd is pinned to 3.9.0, the last release with LD-MRS support.
# SICKAG deleted its own libsick_ldmrs repository, so we use the public copy
# kept by Virya AI ("upstream removed from GitHub").
# The sources are cloned into /ws/driver_src, NOT /ws/src: the CI command
# `pytest -q /ws/src` must only ever see the group's own packages.

# Replay tool, fake LD-MRS sensor used to produce bags from raw captures
COPY tools/ldmrs_fake_sensor.py /opt/ldmrs_fake_sensor.py

RUN git clone --depth 1 https://github.com/virya-ai/libsick_ldmrs.git driver_src/libsick_ldmrs && \
    git clone --branch 3.9.0 --depth 1 https://github.com/SICKAG/sick_scan_xd.git driver_src/sick_scan_xd

# Build dependencies declared by the two driver packages
RUN rosdep init || true && rosdep update && \
    apt-get update && \
    rosdep install --from-paths driver_src/libsick_ldmrs driver_src/sick_scan_xd --ignore-src -r -y && \
    rm -rf /var/lib/apt/lists/*

# Build 1, the LD-MRS decoder library
RUN source /opt/ros/jazzy/setup.bash && \
    colcon build --base-paths /ws/src /ws/driver_src \
      --packages-select libsick_ldmrs --event-handlers console_direct+

# Workaround (2026-12-03): sick_scan_xd asks the linker for a library named
# SickLDMRS, but the library is built as sick_ldmrs. Give it that second name.
RUN ln -s /ws/install/libsick_ldmrs/lib/libsick_ldmrs.so.0 \
          /ws/install/libsick_ldmrs/lib/libSickLDMRS.so

# Build 2, the driver, with the library folder on the linker search path
RUN source /opt/ros/jazzy/setup.bash && source install/setup.bash && \
    colcon build --base-paths /ws/src /ws/driver_src \
      --packages-select sick_scan_xd --cmake-args \
      " -DROS_VERSION=2" \
      " -DCMAKE_EXE_LINKER_FLAGS=-L/ws/install/libsick_ldmrs/lib" \
      " -DCMAKE_SHARED_LINKER_FLAGS=-L/ws/install/libsick_ldmrs/lib" \
      --event-handlers console_direct+

# Entrypoint: loads ROS 2 and the workspace before any command
RUN printf '%s\n' '#!/bin/bash' 'set -e' \
        'source /opt/ros/jazzy/setup.bash' 'source /ws/install/setup.bash' 'exec "$@"' \
        > /entrypoint.sh && chmod +x /entrypoint.sh \
    && echo 'source /ws/install/setup.bash' >> /root/.bashrc
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
