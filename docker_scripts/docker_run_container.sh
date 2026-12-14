#!/bin/bash
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

# Enable X11 forwarding for GUI applications (Gazebo, RViz, RQt) on the host if available
if [ -n "${DISPLAY:-}" ] && command -v xhost >/dev/null 2>&1; then
    xhost +local:docker >/dev/null 2>&1 || true
    xhost +local:root >/dev/null 2>&1 || true
fi

GPU_ARGS=()
if [ "${ROVER_GPU:-1}" != "0" ] && command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi >/dev/null 2>&1; then
    GPU_ARGS=(
        --gpus all
        --runtime=nvidia
        -e NVIDIA_VISIBLE_DEVICES=all
        -e NVIDIA_DRIVER_CAPABILITIES=graphics,compute,utility
        -e __GLX_VENDOR_LIBRARY_NAME=nvidia
    )
    echo "GPU: NVIDIA GPU detected -> hardware rendering (NVIDIA)"
elif [ "${ROVER_GPU:-1}" != "0" ] && [ -e /dev/dxg ] && [ -d /usr/lib/wsl ]; then
    GPU_ARGS=(--device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro)
    echo "GPU: WSL2 /dev/dxg found -> hardware rendering (Mesa d3d12)"
else
    echo "GPU: not available -> software rendering"
fi

# Run the Docker container, automatically build the workspace, and launch an interactive bash shell
docker run -it --rm \
    --name rover_project_cnt \
    --net=host \
    --ipc=host \
    --privileged \
    "${GPU_ARGS[@]}" \
    -e DISPLAY="${DISPLAY:-:0}" \
    -e ROVER_GPU="${ROVER_GPU:-1}" \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "${SCRIPT_DIR}/../src:/root/ros2_ws/src:rw" \
    rover_project_image:latest \
    bash -c "source /opt/ros/humble/setup.bash && source /root/gz_ros2_control_ws/install/setup.bash && cd /root/ros2_ws && colcon build --symlink-install && source /root/ros2_ws/install/setup.bash && exec bash"