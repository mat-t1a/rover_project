# Autonomous Planetary Surface Sampling Rover

🤖 **A simulated mobile manipulator that explores a Martian surface on its own, finds coloured
geological samples, picks them up with its arm and drops each one into the container compartment
of its colour.**

- 🧩 **Stack**: ROS 2 Humble, Gazebo Harmonic, Nav2, slam_toolbox, MoveIt 2, ros2_control,
  py_trees, aruco_ros.
- 🐳 **Fully self-contained in Docker**: the project is entirely containerized and runs independently
  of the host environment. This README covers building and running the project.
- 🎓 **Robotics Lab 2026** project. The two robots, **Fra2mo** and **Armando**, come from the
  Robotics Lab class: reusing them was one of the goals of the project.
- ⚠️ **Declaration on the Use of AI Tools**: AI-assisted tools, specifically Claude (Anthropic)
  through Claude Code, were employed during the development of this project to support software
  implementation, technical documentation, and simulation testing.

How the project works (robot, mission, architecture, packages, all launch commands,
configuration) is in [`src/README.md`](src/README.md); each package has its own README too.

---

## 🔭 What it does

One robot, three parts that move together (Fra2mo and Armando joined by the container):

| Part | Role |
|---|---|
| **Fra2mo** | differential-drive base with LiDAR and RealSense D435: localization, navigation, exploration, long-range sample detection |
| **Container** | passive trailer with 4 compartments and an ArUco marker per compartment |
| **Armando** | 4-DoF arm on the container, with gripper and eye-in-hand camera: pick and place |

In the world `mars_full` (a closed 14×14 m arena with rocks, an open ring and 9 cubic samples of
4 colours) one launch command runs the whole mission: the rover explores (SLAM + frontier
exploration, or AMCL + waypoint patrol); both cameras detect the samples; for each sample the
rover stops near it with the container rear facing it; the arm picks it and deposits it in the
compartment of its colour, found through the ArUco markers; the exploration resumes. Base and arm
never move at the same time, and every failure ends with the arm back in HOME.

```mermaid
flowchart LR
    A[Host Machine] --> B[docker_scripts]
    B --> C[Container: ROS 2 Humble + Gazebo Harmonic]
    C --> D[rover_mission mission.launch.py]
    D --> E[Explore: SLAM / AMCL + Nav2]
    E --> F[Detect samples: D435 + Armando camera]
    F --> G[Approach with Fra2mo]
    G --> H[Pick and place with Armando]
    H --> E
```

![The world mars_full in Gazebo, with the rover at its spawn pose](src/media/gazebo_world.jpg)

---

## 📊 Results

Two complete missions were recorded in simulation, one per localization mode, each stopped after
5 deposited samples.

| SLAM + explore_lite | AMCL + waypoint patrol |
|---|---|
| ![SLAM mission: navigation, pick and deposit](src/media/mission_slam.gif) | ![AMCL mission: navigation, pick and deposit](src/media/mission_amcl.gif) |

First mission cycle of each recorded mission, replayed in Gazebo (about 0.85× real time): the
rover drives to the red sample, Armando picks it and deposits it in the red compartment of the
container, then returns to HOME.

| Criterion | Result |
|---|---|
| A sample is collected: deposited in the compartment of its colour, arm back in HOME | 10 of 11 mission cycles; 10 of 10 attempted samples collected (one at its retry) |
| Each sample goes to the compartment of its colour | 10 / 10 |
| The base never moves while the arm is out of HOME | 0 s over 250 s of base motion |
| After a failure the arm is in HOME and the sample is retried | 1 / 1 |
| Armando's pick-and-place goals succeed | 10 / 10, 29.5–34.8 s each |
| The rover stops with the sample in the pick window (0.18–0.21 m), centred within 0.05 rad | 10 / 10 |
| Every sample of the world is collected | not measured: the runs were stopped at 5 of 9 |

🧪 **4-sample verification:** SLAM and AMCL each reached 4 deposited samples, every one in the
compartment of its colour, without any failed cycle (SLAM 2403 s, AMCL 2288 s of wall-clock time). Details:
[`src/README.md` → Results](src/README.md#-results).

![Pick and place sequence in Gazebo](src/media/pick_sequence.jpg)

![Maps, rover paths and samples of the SLAM and AMCL missions](src/media/results_maps.png)

All criteria, metrics per sub-system and figures: [`src/README.md` → Results](src/README.md#-results).

---

## 🗂️ Repository layout

```text
rover_project/
├── README.md                  this file: overview, results and Docker
├── docker_scripts/            Docker image and development container
│   ├── Dockerfile
│   ├── docker_build_image.sh
│   ├── docker_run_container.sh
│   └── docker_connect.sh
└── src/                       colcon workspace sources (mounted in the container at /root/ros2_ws/src)
    ├── README.md              how the project works: robot, mission, packages, launch commands
    ├── media/                 images of the READMEs (results, Gazebo and RViz views)
    ├── rover_description/     robot model: URDF/xacro, meshes, sensors, SRDF
    ├── rover_bringup/         Gazebo simulation: world, controllers, bridge
    ├── armando_kdl/           KDL dynamic model of the arm
    ├── armando_controller/    arm trajectory controller (feedback linearization)
    ├── rover_manipulation/    MoveIt 2, arm goals, gripper
    ├── rover_perception/      sample detectors, ArUco markers
    ├── rover_localization/    slam_toolbox or AMCL, saved map
    ├── rover_navigation/      Nav2
    ├── rover_exploration/     explore_lite start-up
    ├── rover_interfaces/      mission action, services, message
    ├── rover_mission/         Behavior Tree mission, pick-and-place server, sample registry
    └── m-explore-ros2/        third-party explore_lite, unmodified
```

📦 **Third-party code:** `src/m-explore-ros2` is the ROS 2 port of `m-explore` (explore_lite),
included unmodified with its own `LICENSE`; its `map_merge` package is disabled with
`COLCON_IGNORE`.

---

## 💻 Requirements (host)

- Docker installed.
- Linux, Windows (WSL2) or macOS.
- GUI support: an X server for the Gazebo and RViz windows (the run script calls `xhost +local:docker` when
  `DISPLAY` is set); without a display, run headless with `gui:=false rviz:=false`.
- Disk: about 5 GB for the image.
- Optional GPU: NVIDIA with the NVIDIA container runtime, or WSL2 with `/dev/dxg`; without it the
  simulation falls back to much slower software rendering.

Everything else (ROS 2 Humble, Gazebo Harmonic, Nav2, MoveIt 2, …) is in the Docker image.

---

## 🚀 Docker: from zero to a running mission

**1. Clone** the repository:

```bash
git clone <repository-url> rover_project
cd rover_project/docker_scripts
```

**2. Build the image** `rover_project_image` (once, and again whenever the Dockerfile changes); it copies
`src/` into the image and builds the workspace once:

```bash
./docker_build_image.sh
```

**3. Start the development container** `rover_project_cnt`: the script detects the GPU (NVIDIA, WSL2 or
none), mounts `../src` read-write on `/root/ros2_ws/src`, runs `colcon build --symlink-install`
in `/root/ros2_ws` and opens a shell with the workspace sourced:

```bash
./docker_run_container.sh
ROVER_GPU=0 ./docker_run_container.sh      # force software rendering
```

**4. Launch the mission** inside the container: Gazebo and RViz open, the arm moves to HOME, then
the rover explores and picks and deposits every sample it finds.

```bash
ros2 launch rover_mission mission.launch.py
ros2 launch rover_mission mission.launch.py localization:=amcl    # AMCL on the saved map + waypoint patrol
ros2 launch rover_mission mission.launch.py gui:=false rviz:=false   # headless
```

**5. A second shell** in the same container, from another host terminal:

```bash
cd rover_project/docker_scripts
./docker_connect.sh
```

```bash
source /root/ros2_ws/install/setup.bash
ros2 topic echo /sample_registry/samples
```

Every other launch file, argument and command is in [`src/README.md`](src/README.md).

---

## 🐳 Docker files

| File | Purpose |
|---|---|
| **`docker_scripts/Dockerfile`** | Image based on `osrf/ros:humble-desktop`. Installs Gazebo Harmonic from the OSRF repository and `ros-humble-ros-gzharmonic`, then Nav2, slam_toolbox, MoveIt 2, ros2_control, realsense2_description, depth_image_proc, aruco_ros, py_trees, `python3-opencv`. Builds `gz_ros2_control` from source (pinned commit, not released as a binary for Humble + Harmonic), checks the Python vision stack and builds the workspace. |
| **`docker_scripts/docker_build_image.sh`** | Copies `../src` to `tmp_sources/`, runs `docker build --network=host -t rover_project_image`, removes the copy. |
| **`docker_scripts/docker_run_container.sh`** | Allows local X clients, detects the GPU and starts `rover_project_cnt` with `--rm --net=host --ipc=host --privileged`, the X11 socket and `../src` mounted on `/root/ros2_ws/src`; builds the workspace and opens a shell. |
| **`docker_scripts/docker_connect.sh`** | `docker exec -it <container> bash`; the container defaults to `rover_project_cnt`, another one can be given as first argument. |

| Container environment | Value | Meaning |
|---|---|---|
| `ROS_DOMAIN_ID` | `97` | DDS domain of the project |
| `RMW_IMPLEMENTATION` | `rmw_cyclonedds_cpp` | CycloneDDS middleware |
| `GZ_VERSION` | `harmonic` | Gazebo version used by ros_gz and gz_ros2_control |
| `ROVER_GPU` | `1` (default) or `0` | `0` forces software rendering |

| Container path | Content |
|---|---|
| `/root/ros2_ws/src` | the host `src/` (bind mount) |
| `/root/ros2_ws/install`, `build`, `log` | workspace build, inside the container |
| `/root/gz_ros2_control_ws/install` | `gz_ros2_control` built from source |

---

## 🛠️ Working in the container

- **The workspace is a bind mount:** host edits are visible in the container at once; rebuild in
  `/root/ros2_ws` with `colcon build --symlink-install`. When files are moved or deleted in
  `src/`, colcon keeps stale copies in `install/`: rebuild that package from clean.

  ```bash
  rm -rf build/<pkg> install/<pkg> && colcon build --symlink-install --packages-select <pkg>
  ```

- **Stopping:** the container runs with `--rm`, so exiting its first shell removes it; sources
  stay on the host, but the build is redone at the next start.
- **Do not `pip install` OpenCV or numpy:** recent wheels pull numpy 2, which breaks `cv_bridge`
  and `tf_transformations`. OpenCV comes from apt (`python3-opencv`) and the image build fails if
  the vision stack is broken; install any new dependency with apt in the Dockerfile.
- **Gazebo Harmonic on Humble:** use the `ros-humble-ros-gzharmonic` packages; the
  `ros-humble-ros-gz*` packages from packages.ros.org are built for Gazebo Fortress.
