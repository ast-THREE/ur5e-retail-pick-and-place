ARG ROS_BASE=osrf/ros:jazzy-desktop@sha256:2f520187e84304fffb60d19c9a7d8e2e79d563a6e579a090427e5994eb1b8c45
FROM ${ROS_BASE}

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

