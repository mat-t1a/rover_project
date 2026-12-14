FROM osrf/ros:humble-desktop

# Container non-interactive environment and locale configuration
ENV DEBIAN_FRONTEND=noninteractive \
    LANG=en_US.UTF-8 \
    LC_ALL=en_US.UTF-8 \
    HOME=/root \
    ROS_DISTRO=humble \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    ROS_DOMAIN_ID=97 \
    GZ_VERSION=harmonic \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=graphics,compute,utility \
    __GLX_VENDOR_LIBRARY_NAME=nvidia

WORKDIR /root

# Configure apt to retry on transient network/mirror errors
RUN echo 'Acquire::Retries "5";' > /etc/apt/apt.conf.d/80retries

# 1. Install essential build tools, dependencies, and Gazebo Harmonic from OSRF repositories
RUN apt-get update && apt-get install -y --no-install-recommends \
    lsb-release \
    gnupg \
    curl \
    wget \
    build-essential \
    python3-pip \
    python3-colcon-common-extensions \
    python3-vcstool \
    locales \
    git \
    sudo \
    mesa-utils \
    libgl1 \
    libglx0 \
    && curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" > /etc/apt/sources.list.d/gazebo-stable.list \
    && apt-get update && apt-get install -y --no-install-recommends \
    gz-harmonic \
    libgz-sim8-plugins \
    && locale-gen en_US.UTF-8 \
    && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 \
    && rm -rf /var/lib/apt/lists/*

# 2. Install complete ROS 2 stack (Navigation2, SLAM Toolbox, MoveIt 2, Control, RViz, RQt, RealSense)
RUN apt-get update -o Acquire::Retries=5 && apt-get install -y --no-install-recommends \
    ros-humble-rclcpp \
    ros-humble-sensor-msgs \
    ros-humble-std-msgs \
    ros-humble-control-msgs \
    ros-humble-geometry-msgs \
    ros-humble-std-srvs \
    ros-humble-tf2 \
    ros-humble-tf2-ros \
    ros-humble-tf-transformations \
    ros-humble-urdf \
    ros-humble-urdf-launch \
    ros-humble-xacro \
    ros-humble-joint-state-publisher-gui \
    ros-humble-rviz2 \
    ros-humble-rqt* \
    ros-humble-robot-state-publisher \
    # ros_gz built for Gazebo HARMONIC (packages.osrfoundation.org). The ros-humble-ros-gz* and
    # ros-humble-gz-ros2-control packages of packages.ros.org are built for Gazebo FORTRESS and
    # cannot load Harmonic models/plugins: they must NOT be installed together with gz-harmonic.
    ros-humble-ros-gzharmonic \
    ros-humble-controller-manager \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-joint-state-broadcaster \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-slam-toolbox \
    ros-humble-robot-localization \
    ros-humble-imu-tools \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-realsense2-description \
    # point_cloud_xyz_node: D435 point cloud from depth image + camera_info (rover_bringup)
    ros-humble-depth-image-proc \
    liborocos-kdl-dev \
    ros-humble-kdl-parser \
    ros-humble-moveit \
    ros-humble-moveit-ros-planning-interface \
    ros-humble-moveit-ros-move-group \
    ros-humble-moveit-plugins \
    ros-humble-moveit-kinematics \
    xvfb \
    && rm -rf /var/lib/apt/lists/*

# 2b. gz_ros2_control for Humble + Gazebo Harmonic: not released as a binary, built from source
#     (humble branch, GZ_VERSION=harmonic -> links gz-sim8). Underlay workspace, sourced before ros2_ws.
ARG GZ_ROS2_CONTROL_COMMIT=fdd7ab94f318e9ed118e0038390e14430c4465d6
RUN mkdir -p /root/gz_ros2_control_ws/src \
    && git clone https://github.com/ros-controls/gz_ros2_control.git /root/gz_ros2_control_ws/src/gz_ros2_control \
    && git -C /root/gz_ros2_control_ws/src/gz_ros2_control checkout ${GZ_ROS2_CONTROL_COMMIT} \
    && /bin/bash -lc "source /opt/ros/${ROS_DISTRO}/setup.bash \
        && cd /root/gz_ros2_control_ws \
        && colcon build --packages-select gz_ros2_control --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF" \
    && rm -rf /root/gz_ros2_control_ws/build /root/gz_ros2_control_ws/log

# 2c. Project dependencies available as Humble binaries:
#     - aruco_ros / aruco_msgs : ArUco detection, as in the Robotics Lab class reference
#     - py_trees               : mission Behavior Tree (rover_mission, Python)
#     - python3-opencv / python3-transforms3d : OpenCV 4.5.4 (with cv2.aruco) and transforms3d from
#       Ubuntu, built against the system numpy 1.21 like cv_bridge and tf_transformations.
#       Do NOT pip-install opencv-python / opencv-contrib-python / numpy: recent wheels pull numpy 2,
#       which breaks cv_bridge (KeyError in cv2_to_imgmsg) and tf_transformations.
RUN apt-get update -o Acquire::Retries=5 && apt-get install -y --no-install-recommends \
    ros-humble-aruco-ros \
    ros-humble-aruco-msgs \
    ros-humble-py-trees \
    ros-humble-tf2-tools \
    ros-humble-teleop-twist-keyboard \
    python3-opencv \
    python3-transforms3d \
    && rm -rf /var/lib/apt/lists/*

# 2d. explore_lite (m-explore-ros2) is NOT installed here: it is a package of the project workspace
#     (src/m-explore-ros2, map_merge excluded with COLCON_IGNORE) and is built with the other sources.
#     Its dependencies (nav2_costmap_2d, map_msgs, ...) come with ros-humble-navigation2.

# 3. Sanity check of the Python vision stack (fails the build if numpy 2 or a broken cv_bridge sneaks in)
RUN /bin/bash -lc "source /opt/ros/${ROS_DISTRO}/setup.bash && python3 -c \"\
import numpy, cv2, tf_transformations; \
from cv_bridge import CvBridge; \
assert int(numpy.__version__.split('.')[0]) < 2, numpy.__version__; \
m = CvBridge().cv2_to_imgmsg(numpy.zeros((4, 4, 3), numpy.uint8), 'bgr8'); \
assert CvBridge().imgmsg_to_cv2(m).shape == (4, 4, 3); \
cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL); \
print('vision stack OK: numpy', numpy.__version__, 'opencv', cv2.__version__)\""

# Create ROS 2 workspace structure
RUN mkdir -p /root/ros2_ws/src
COPY tmp_sources/ /root/ros2_ws/src/
WORKDIR /root/ros2_ws

# Initial build of the workspace (if any temporary sources are provided)
RUN /bin/bash -lc "source /opt/ros/${ROS_DISTRO}/setup.bash \
    && source /root/gz_ros2_control_ws/install/setup.bash \
    && cd /root/ros2_ws \
    && colcon build --symlink-install"

# 3b. OpenGL backend selection (sourced by the entrypoint and by .bashrc):
#     1) NVIDIA GPU on Linux/AWS (when NVIDIA driver/runtime is active and ROVER_GPU != 0)
#     2) WSL2 host GPU via /dev/dxg + /usr/lib/wsl/lib
#     3) Fallback to software rendering (llvmpipe)
RUN printf '%s\n' \
    '# Selects the OpenGL backend: NVIDIA GPU, WSL2 d3d12, or software (llvmpipe)' \
    'if [ "${ROVER_GPU:-1}" != "0" ] && { [ -n "${NVIDIA_VISIBLE_DEVICES:-}" ] && command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi >/dev/null 2>&1; }; then' \
    '  unset LIBGL_ALWAYS_SOFTWARE' \
    '  unset GALLIUM_DRIVER' \
    '  export __GLX_VENDOR_LIBRARY_NAME=nvidia' \
    '  export NVIDIA_DRIVER_CAPABILITIES="${NVIDIA_DRIVER_CAPABILITIES:-graphics,compute,utility}"' \
    'elif [ "${ROVER_GPU:-1}" != "0" ] && [ -e /dev/dxg ] && [ -d /usr/lib/wsl/lib ]; then' \
    '  unset LIBGL_ALWAYS_SOFTWARE' \
    '  export GALLIUM_DRIVER=d3d12' \
    '  case ":${LD_LIBRARY_PATH}:" in *":/usr/lib/wsl/lib:"*) ;; *) export LD_LIBRARY_PATH=/usr/lib/wsl/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH} ;; esac' \
    'else' \
    '  unset GALLIUM_DRIVER' \
    '  export LIBGL_ALWAYS_SOFTWARE=1' \
    'fi' \
    > /usr/local/bin/rover_gl_env.sh

# 4. Create the entrypoint script to configure environment variables at runtime
RUN echo '#!/bin/bash' > /entrypoint.sh && \
    echo 'source /opt/ros/humble/setup.bash' >> /entrypoint.sh && \
    echo 'source /root/gz_ros2_control_ws/install/setup.bash' >> /entrypoint.sh && \
    echo '[ -f /root/ros2_ws/install/setup.bash ] && source /root/ros2_ws/install/setup.bash' >> /entrypoint.sh && \
    echo 'export GZ_VERSION=harmonic' >> /entrypoint.sh && \
    echo 'export ROS_DOMAIN_ID=97' >> /entrypoint.sh && \
    echo 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' >> /entrypoint.sh && \
    echo 'source /usr/local/bin/rover_gl_env.sh' >> /entrypoint.sh && \
    echo 'exec "$@"' >> /entrypoint.sh && \
    chmod +x /entrypoint.sh

# Configure interactive bash shell for root user
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc \
    && echo "source /root/gz_ros2_control_ws/install/setup.bash" >> /root/.bashrc \
    && echo "[ -f /root/ros2_ws/install/setup.bash ] && source /root/ros2_ws/install/setup.bash" >> /root/.bashrc \
    && echo "export GZ_VERSION=harmonic" >> /root/.bashrc \
    && echo "export ROS_DOMAIN_ID=97" >> /root/.bashrc \
    && echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> /root/.bashrc \
    && echo "source /usr/local/bin/rover_gl_env.sh" >> /root/.bashrc

ENTRYPOINT ["/entrypoint.sh"]
WORKDIR /root/ros2_ws
CMD ["/bin/bash", "-i"]