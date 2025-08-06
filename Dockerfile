ARG ROS_DISTRO=humble  
FROM ros:$ROS_DISTRO

SHELL ["/bin/bash", "-c"]

RUN apt-get update \
    && apt-get install -q -y --no-install-recommends \
    tmux nano nginx wget netcat \
    ros-${ROS_DISTRO}-mavros ros-${ROS_DISTRO}-mavros-extras ros-${ROS_DISTRO}-mavros-msgs \
    ros-${ROS_DISTRO}-geographic-msgs \
    ros-${ROS_DISTRO}-foxglove-bridge \
    ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
    ros-${ROS_DISTRO}-nmea-msgs \
    ros-${ROS_DISTRO}-rtcm-msgs \
    ros-${ROS_DISTRO}-rcutils \
    # ros-${ROS_DISTRO}-rcutils-dev \
    ros-${ROS_DISTRO}-rosidl-default-generators \
    ros-${ROS_DISTRO}-rosidl-runtime-c \
    ros-${ROS_DISTRO}-rosidl-typesupport-c \
    ros-${ROS_DISTRO}-rosidl-typesupport-fastrtps-c \
    ros-${ROS_DISTRO}-ament-cmake \
    ros-${ROS_DISTRO}-ament-cmake-core \
    ros-${ROS_DISTRO}-ament-cmake-python \
    ros-${ROS_DISTRO}-ament-package \
    ros-${ROS_DISTRO}-ament-lint-auto \
    ros-${ROS_DISTRO}-rosidl-cmake \
    ros-${ROS_DISTRO}-ros-environment \
    build-essential \
    cmake \
    libasio-dev \
    git \
    ros-dev-tools \
    python3-dev python3-pip \
    libpython3-dev \
    python3-distutils \
    libc6-dev \
    libcurl4-openssl-dev \
    lm-sensors \
    && apt-get autoremove -y \
    && apt-get clean -y \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir setuptools pip packaging -U

# Set up ROS2 environment
COPY cyclonedds.xml /root/cyclonedds.xml

ENV CYCLONEDDS_URI=file:///root/cyclonedds.xml \
    ROS_DOMAIN_ID=42 \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

    
RUN . "/opt/ros/${ROS_DISTRO}/setup.sh" \
&& ros2 run mavros install_geographiclib_datasets.sh \
&& echo "source /ros_entrypoint.sh" >> ~/.bashrc

WORKDIR /workspace
RUN mkdir -p src
WORKDIR /workspace/src

# Build ublox GPS workspace
RUN git clone --branch ros2 https://github.com/KumarRobotics/ublox.git \
    && git clone https://github.com/ros/diagnostics.git -b ros2 \
    && git clone https://github.com/ros-drivers/nmea_msgs.git -b ros2 \
    && git clone https://github.com/tilk/rtcm_msgs.git \
    && cd /workspace \
    && source /opt/ros/${ROS_DISTRO}/setup.sh \
    #&& export CMAKE_PREFIX_PATH="/opt/ros/${ROS_DISTRO}:${CMAKE_PREFIX_PATH}" \
    #&& export PKG_CONFIG_PATH="/opt/ros/${ROS_DISTRO}/lib/pkgconfig:${PKG_CONFIG_PATH}" \
    # && rosdep init || true \
    # && rosdep update \
    # && rosdep install --from-paths src --ignore-src -r -y \
    && colcon build \
    && echo "source /workspace/install/setup.bash" >> ~/.bashrc
# Setup ttyd for web terminal interface
ADD files/install-ttyd.sh /install-ttyd.sh
RUN bash /install-ttyd.sh && rm /install-ttyd.sh
COPY files/tmux.conf /etc/tmux.conf

RUN mkdir -p /site
COPY files/register_service /site/register_service
COPY files/nginx.conf /etc/nginx/nginx.conf
COPY files/zed_f9p_config.yaml /opt/zed_f9p_config.yaml

ADD files/start.sh /start.sh

# Add docker configuration
LABEL version="0.0.3"
LABEL permissions='{\
  "NetworkMode": "host",\
  "HostConfig": {\
    "Binds": [\
      "/dev:/dev:rw",\
      "/usr/blueos/extensions/ros2/:/home/persistent_ws/:rw"\
    ],\
    "Privileged": true,\
    "NetworkMode": "host"\
  },\
  "Env": [\
    "BOAT_NAME=blueboat", \
    "FCU_URL=tcp://0.0.0.0:5777@", \
    "IMU_STREAMRATE=200", \
    "RC_STREAMRATE=50" \
  ]\
}'
LABEL authors='[\
  {\
    "name": "Marko Alten",\
    "email": "marko.alten@tum.de"\
  }\
]'
LABEL company='{\
  "about": "",\
  "name": "Technical University of Munich | Chair of Robotics and System Intelligence",\
  "email": ""\
}'
LABEL readme="https://raw.githubusercontent.com/tum-erl/blueos-ros2/refs/heads/main/README.md"
LABEL type="other"
LABEL tags='[\
  "ros2",\
  "robot"\
]'

# Keep bash alive even if there is an error
RUN echo "set +e" >> ~/.bashrc
ENTRYPOINT [ "/start.sh" ]