ARG ROS_BASE=osrf/ros:jazzy-desktop@sha256:2f520187e84304fffb60d19c9a7d8e2e79d563a6e579a090427e5994eb1b8c45
FROM ${ROS_BASE} AS development

ARG DEBIAN_FRONTEND=noninteractive
ARG USER_UID=1000
ARG USER_GID=1000

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ur-simulation-gz \
    ros-jazzy-ur-robot-driver \
    ros-jazzy-moveit \
    ros-jazzy-ros-gz \
    python3-colcon-common-extensions \
    python3-numpy \
    mesa-utils libgl1-mesa-dri xauth xvfb x11-utils procps \
    && dpkg-query -W -f='${binary:Package}\t${Version}\n' > /opt/wipro-package-versions.tsv \
    && rm -rf /var/lib/apt/lists/*

# Runtime controllers do not depend on their optional ROS command-line tools.
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ros2controlcli python3-opencv python3-scipy \
    && dpkg-query -W -f='${binary:Package}\t${Version}\n' > /opt/wipro-package-versions.tsv \
    && rm -rf /var/lib/apt/lists/*

# Ubuntu images may already contain an account with UID 1000. Reuse that UID
# instead of assuming its account name. Host-owned bind mounts stay writable.
RUN if ! getent group "${USER_GID}" >/dev/null; then groupadd --gid "${USER_GID}" robot; fi \
    && if ! getent passwd "${USER_UID}" >/dev/null; then \
         useradd --uid "${USER_UID}" --gid "${USER_GID}" --home-dir /home/robot --shell /bin/bash robot; \
       fi \
    && mkdir -p /home/robot /workspace \
    && chown "${USER_UID}:${USER_GID}" /home/robot /workspace

COPY --chmod=0755 docker/entrypoint.sh /usr/local/bin/wipro-entrypoint
ENV HOME=/home/robot \
    ROS_DISTRO=jazzy \
    QT_QPA_PLATFORM=xcb \
    QT_X11_NO_MITSHM=1
USER ${USER_UID}:${USER_GID}
WORKDIR /workspace
ENTRYPOINT ["/usr/local/bin/wipro-entrypoint"]
CMD ["ros2", "launch", "ur_simulation_gz", "ur_sim_moveit.launch.py", "ur_type:=ur5e", "launch_servo:=false"]

# The review target carries its own source, trained model, and installed overlay.
FROM development AS review
ARG VCS_REF=local
LABEL org.opencontainers.image.source="https://github.com/ast-THREE/ur5e-retail-pick-and-place" \
      org.opencontainers.image.title="UR5e retail pick-and-place" \
      org.opencontainers.image.description="ROS 2 Jazzy, Gazebo Harmonic, trained RGB-D perception and suction pick-and-place. See /opt/wipro/docs/container-review.md for review instructions." \
      org.opencontainers.image.revision="${VCS_REF}"
USER root
COPY ros2_ws/src/ /opt/wipro/ros2_ws/src/
COPY README.md /opt/wipro/README.md
COPY docs/ /opt/wipro/docs/
COPY --chmod=0755 scripts/run-review.sh /opt/wipro/run-review.sh
RUN bash -c 'source /opt/ros/jazzy/setup.bash && cd /opt/wipro/ros2_ws && colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release' \
    && rm -rf /opt/wipro/ros2_ws/build /opt/wipro/ros2_ws/log
USER ${USER_UID}:${USER_GID}
ENV ROS_DOMAIN_ID=58 \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    LIBGL_ALWAYS_SOFTWARE=1 \
    GZ_PARTITION=wipro-review
CMD ["ros2", "launch", "wipro_cell_bringup", "cell.launch.py"]
