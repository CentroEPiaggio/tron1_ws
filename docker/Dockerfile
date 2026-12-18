# TRON1 workspace image (ROS 2, Jazzy by default). Structure from GiorgioSimonini/docker_ws (ros2_flexiv).
# Choose the base image and the ROS distribution in docker-compose.yml, not here!
ARG BASE_IMAGE=ros
ARG ROS_DISTRO=jazzy

FROM ${BASE_IMAGE}:${ROS_DISTRO}-ros-base
# An ARG before FROM is not visible after it: declare it again to use it below.
ARG ROS_DISTRO

# Set by buildx/compose: amd64 or arm64 (robot onboard computer).
ARG TARGETARCH

# Prevent bash to ask for user input which may break the building process
ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    ROS_DISTRO=${ROS_DISTRO}

# Essential packages, build tools, and the system libraries for the MuJoCo viewer (GLFW/X11)
RUN apt update && apt install --no-install-recommends -qqy \
    bash-completion \
    build-essential \
    cmake \
    git \
    sudo \
    wget \
    curl \
    unzip \
    gdb \
    nano \
    iputils-ping \
    openssh-client \
    lsb-release \
    xterm \
    libeigen3-dev \
    libyaml-cpp-dev \
    python3-pip \
    python3-numpy \
    python3-scipy \
    python3-yaml \
    python3-matplotlib \
    python3-pytest \
    libgl1 \
    libgl1-mesa-dri \
    libegl1 \
    libx11-6 \
    libxrandr2 \
    libxinerama1 \
    libxcursor1 \
    libxi6 \
    libxkbcommon0

# ROS 2 packages used by the workspace
RUN apt update && apt install -y --no-install-recommends \
    python3-colcon-argcomplete \
    python3-colcon-common-extensions \
    ros-${ROS_DISTRO}-rclcpp-components \
    ros-${ROS_DISTRO}-pluginlib \
    ros-${ROS_DISTRO}-ament-cmake-gtest \
    ros-${ROS_DISTRO}-robot-state-publisher \
    ros-${ROS_DISTRO}-xacro \
    ros-${ROS_DISTRO}-rviz2 \
    ros-${ROS_DISTRO}-joy \
    ros-${ROS_DISTRO}-joint-state-publisher-gui \
    ros-${ROS_DISTRO}-rosbag2-storage-mcap \
    ros-${ROS_DISTRO}-pinocchio \
    ros-${ROS_DISTRO}-proxsuite

# Python packages: MuJoCo, the limxsdk wheel (same version as the C++ library in
# src/third_party/limxsdk-lowlevel; abi3, so it imports on Python 3.10 and 3.12), and ONNX Runtime
# (Python, only to regenerate the observation-builder test fixture). numpy<2 keeps the apt
# ROS Python packages working. Into the system Python (PEP 668 override): a venv would not be
# seen by the ROS nodes, whose scripts start with #!/usr/bin/python3. The override as a variable,
# not --break-system-packages: Humble's pip 22 does not know that option, and ignores the variable.
RUN PIP_BREAK_SYSTEM_PACKAGES=1 pip3 install --no-cache-dir \
    "numpy<2" \
    mujoco==3.17.0 \
    limxsdk==4.1.2 \
    onnxruntime==1.23.2

# ONNX Runtime C++ (headers + shared library) from the official NuGet package, which carries
# both linux-x64 and linux-arm64 builds. The library's soname is libonnxruntime.so.1.
ARG ORT_VERSION=1.23.2
RUN ORT_ARCH=$([ "${TARGETARCH}" = "arm64" ] && echo linux-arm64 || echo linux-x64) \
    && wget -q -O /tmp/ort.nupkg https://api.nuget.org/v3-flatcontainer/microsoft.ml.onnxruntime/${ORT_VERSION}/microsoft.ml.onnxruntime.${ORT_VERSION}.nupkg \
    && unzip -q /tmp/ort.nupkg -d /tmp/ort \
    && mkdir -p /opt/onnxruntime/include /opt/onnxruntime/lib \
    && cp /tmp/ort/build/native/include/*.h /opt/onnxruntime/include/ \
    && cp /tmp/ort/runtimes/${ORT_ARCH}/native/*.so /opt/onnxruntime/lib/ \
    && ln -s libonnxruntime.so /opt/onnxruntime/lib/libonnxruntime.so.1 \
    && echo /opt/onnxruntime/lib > /etc/ld.so.conf.d/onnxruntime.conf && ldconfig \
    && rm -rf /tmp/ort /tmp/ort.nupkg
ENV ONNXRUNTIME_ROOT=/opt/onnxruntime

# default USER
ARG MYUID=1000
ARG MYGID=1000
ARG USER=docker

RUN OLD_USER=$(awk -v uid="$MYUID" -F ':' '$3==uid {print $1}' /etc/passwd) \
    && if [ -z "${OLD_USER}" ]; then \
        # There is no existing UID equal to MYUID.
        # Create the same user as the host itself. (By default Docker creates the container as root, which is not recommended.)
        addgroup --gid ${MYGID} ${USER} \
        && adduser --gecos "ROS User" --disabled-password --uid ${MYUID} --gid ${MYGID} ${USER} \
        && usermod -a -G dialout ${USER} \
        && echo ${USER}" ALL=(ALL) NOPASSWD: ALL" >> /etc/sudoers.d/99_aptget \
        && chmod 0440 /etc/sudoers.d/99_aptget && chown root:root /etc/sudoers.d/99_aptget ; \
    else \
        usermod -l ${USER} ${OLD_USER} \
        && sudo usermod -d /home/${USER} -m ${USER} \
        && usermod -a -G dialout ${USER} \
        && echo ${USER}" ALL=(ALL) NOPASSWD: ALL" >> /etc/sudoers.d/99_aptget \
        && chmod 0440 /etc/sudoers.d/99_aptget && chown root:root /etc/sudoers.d/99_aptget ; \
    fi

# - add real-time capabilities - #
# Ensure user exists and is in the 'realtime' group
RUN groupadd realtime \
    && if id "$USER" &>/dev/null; then \
      usermod -a -G realtime "$USER"; \
    else \
      groupadd -g $MYGID $USER && \
      useradd -m -u $MYUID -g $MYGID -G realtime -s /bin/bash $USER; \
    fi \
    && echo "$USER ALL=(ALL) NOPASSWD: ALL" >> /etc/sudoers

# Insert real-time limits at the end of the file
RUN sed -i '/# End of file/i \
@realtime soft rtprio 99\n\
@realtime soft priority 99\n\
@realtime soft memlock 1048576\n\
@realtime hard rtprio 99\n\
@realtime hard priority 99\n\
@realtime hard memlock 1048576\n' /etc/security/limits.conf

# Choose to run as user
ENV USER=${USER}
USER ${USER}

# Change HOME environment variable
ENV HOME=/home/${USER}

RUN echo "" >> $HOME/.bashrc \
    && echo "## ROS ##" >> ~/.bashrc \
    && echo "export PS1='[\[\033[1;34m\]DOCKER\[\033[0m\]]${debian_chroot:+($debian_chroot)}\[\033[01;32m\]\u@\h\[\033[00m\]:\[\033[01;34m\]\w\[\033[00m\]\$ '" >> $HOME/.bashrc \
    && echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> $HOME/.bashrc \
    && echo "source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash" >> $HOME/.bashrc \
    && echo "[ -f \"\$WORKSPACE/install/setup.bash\" ] && source \"\$WORKSPACE/install/setup.bash\"" >> $HOME/.bashrc \
    && echo "export RCUTILS_COLORIZED_OUTPUT=1" >> $HOME/.bashrc \
    && echo "export RCUTILS_CONSOLE_OUTPUT_FORMAT='[{severity} {time}] [{name}]: {message} ({function_name}() at {file_name}:{line_number})'" >> $HOME/.bashrc

# Entrypoint: run the command in an interactive shell (see entrypoint.sh). The workspace is mounted at
# run time (compose: working_dir, WORKSPACE), nothing about the host is written into the image.
COPY ./entrypoint.sh /entrypoint.sh
RUN sudo chmod +x /entrypoint.sh ; sudo chown ${USER} /entrypoint.sh

# Clean image
RUN sudo apt clean && sudo rm -rf /var/lib/apt/lists/*

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
