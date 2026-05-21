FROM nvidia/cudagl:11.4.2-devel-ubuntu20.04

ENV DEBIAN_FRONTEND=noninteractive
ENV TZ=Europe/Istanbul

# Fix expired apt keys on old cudagl images
RUN rm -f /etc/apt/sources.list.d/cuda.list /etc/apt/sources.list.d/nvidia-ml.list && \
    apt-key del 7fa2af80 || true && \
    apt-get update && apt-get install -y --no-install-recommends \
    wget gnupg2 ca-certificates && \
    wget https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2004/x86_64/cuda-keyring_1.1-1_all.deb && \
    dpkg -i cuda-keyring_1.1-1_all.deb && rm cuda-keyring_1.1-1_all.deb

# Base build dependencies
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake git curl lsb-release locales \
    sudo nano vim tmux x11-apps mesa-utils \
    libgoogle-glog-dev libeigen3-dev libzmqpp-dev \
    libopencv-dev python3-pip python3-dev \
    && rm -rf /var/lib/apt/lists/*

RUN locale-gen en_US.UTF-8
ENV LANG=en_US.UTF-8

# ROS Noetic
RUN sh -c 'echo "deb http://packages.ros.org/ros/ubuntu focal main" > /etc/apt/sources.list.d/ros-latest.list' && \
    curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | apt-key add - && \
    apt-get update && apt-get install -y --no-install-recommends \
    ros-noetic-desktop-full \
    python3-rosdep python3-rosinstall python3-rosinstall-generator \
    python3-wstool python3-vcstool python3-catkin-tools \
    ros-noetic-octomap-msgs ros-noetic-octomap-ros ros-noetic-joy \
    protobuf-compiler libprotobuf-dev \
    && rm -rf /var/lib/apt/lists/*

RUN rosdep init && rosdep update

# Non-root user
ARG USERNAME=dev
ARG UID=1000
ARG GID=1000
RUN groupadd --gid $GID $USERNAME && \
    useradd  --uid $UID --gid $GID -m $USERNAME -s /bin/bash && \
    echo "$USERNAME ALL=(ALL) NOPASSWD:ALL" >> /etc/sudoers
USER $USERNAME
WORKDIR /home/$USERNAME

# Auto-source ROS and workspace on every shell
RUN echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc && \
    echo "source ~/catkin_ws/devel/setup.bash 2>/dev/null || true" >> ~/.bashrc && \
    echo "export FLIGHTMARE_PATH=~/catkin_ws/src/flightmare" >> ~/.bashrc

CMD ["/bin/bash"]
