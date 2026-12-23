FROM ghcr.io/adorno-lab/clerice_g1/sas_unitree_g1_jazzy:latest AS control_template
SHELL ["/bin/bash", "-c"]
ENV BASH_ENV="/etc/bash_env"

COPY ./software/ROS2/ros2_ws/src/control_template /app/software/ROS2/ros2_ws/src/control_template
RUN source /etc/bash_env && \
    cd /app/software/ROS2/ros2_ws && \
    colcon build --packages-select control_template


# CoppeliaSim 4.7 on top of the control template (amd64 only)
FROM control_template AS coppeliasim
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        libx11-6 libxcb1 libxau6 libgl1-mesa-dev \
        dbus-x11 x11-utils libxkbcommon-x11-0 \
        libavcodec-dev libavformat-dev libswscale-dev \
        libraw1394-11 libmpfr6 libusb-1.0-0 && \
    apt-get clean && \
    rm -rf /var/lib/apt/lists/*
RUN pip3 install --no-cache-dir --break-system-packages pyzmq cbor2

ENV COPPELIASIM_PATH=/root/utils/CoppeliaSim_Edu_V4_7_0_rev4_Ubuntu24_04
COPY --from=murilomarinho/coppeliasim:noble_470rev4 ${COPPELIASIM_PATH} ${COPPELIASIM_PATH}
COPY --from=murilomarinho/coppeliasim:noble_470rev4 /root/.CoppeliaSim /root/.CoppeliaSim
