# rover_exploration

🤖 **Autonomous frontier exploration with explore_lite** (vendor package `m-explore-ros2`,
unmodified), which sends its goals to Nav2's `NavigateToPose`. **SLAM only:** explore_lite looks
for frontiers on the live `/map` of slam_toolbox, which grows while the rover moves; with AMCL the
map is already complete and there is nothing to explore. It starts only explore_lite: SLAM and
Nav2 must already be running.

![Known area of the arena during the recorded SLAM mission](../media/results_slam_coverage.png)

Known area during the recorded SLAM mission (exploration paused at every sample); the mission was
stopped after 5 deposits, at 89.0 %.

Dependencies: `explore_lite` (from `m-explore-ros2` in this workspace), `nav2_msgs`,
`nav2_simple_commander`, `rclpy`, `std_srvs`.

---

## 🗂️ Layout

```text
rover_exploration/
├── src/initial_motion.py           waits for Nav2, initial spin and short drive
├── config/explore_params.yaml      explore_lite parameters
└── launch/explore.launch.py        initial_motion.py → explore_lite
```

---

## 🔭 Start-up sequence

`initial_motion.py` (nav2_simple_commander `BasicNavigator`) runs three steps, then
`explore.launch.py` starts `explore_node` (explore_lite) with an `OnProcessExit` event handler:

1. **Wait for Nav2**: `/lifecycle_manager_navigation/is_active` answers true (all the Nav2
   servers active; their costmaps also need the TF `map → fra2mo_base_footprint` of the SLAM).
2. **Initial spin** with Nav2's `Spin` (parameter `initial_spin_yaw`, 1.57 rad).
3. **Short straight drive** with Nav2's `DriveOnHeading` (parameter `initial_drive_distance`,
   0.3 m), checked for collisions on the local costmap.

💡 **Why the drive:** slam_toolbox processes a new scan only after a translation (its pre-filter
ignores the heading). After one scan, with `min_pass_through` 2, only a disc of about 2.5 m is
known, whose rim is one ring-shaped frontier centred on the rover: Nav2 reports that goal reached
at once and explore_lite would send it again forever (verified in Gazebo after a pure spin). The
drive gives SLAM a second scan from another pose; the spin also turns the LiDAR's rear blind
sector away.

---

## ⚙️ Configuration (`config/explore_params.yaml`)

Values of `explore_lite/config/params.yaml`, except those marked `ROVER`:

| Key | Value | Meaning |
|---|---|---|
| `robot_base_frame` | `fra2mo_base_footprint` | rover frame (vendor default `base_link`) |
| `costmap_topic`, `costmap_updates_topic` | `map`, `map_updates` | live map of slam_toolbox and its incremental updates |
| `return_to_init` | `true` | at the end the rover returns to its initial pose |
| `planner_frequency` | 0.15 Hz | frontier search rate |
| `progress_timeout` | 60 s (vendor 30) | slow goals around rocks are not dropped too early |
| `potential_scale`, `orientation_scale`, `gain_scale` | 3.0, 0.0, 1.0 | frontier cost: distance, orientation (ignored), size |
| `min_frontier_size` | 0.5 m (vendor 0.75) | gaps between rocks and small shadow areas still count |
| `transform_tolerance` | 0.3 s | TF tolerance |
| `visualize` | `true` | frontiers on `explore/frontiers` (RViz) |

🏁 **How explore_lite ends:** a frontier is blacklisted forever when its goal ends ABORTED or the
rover does not get closer for `progress_timeout`; the exploration ends with "All frontiers
traversed/tried out" when every remaining frontier is blacklisted, and with "No frontiers found"
when every remaining frontier is shorter than `min_frontier_size`.

---

## 🚀 Launch: explore.launch.py

| Argument | Default | Meaning |
|---|---|---|
| `params_file` | `config/explore_params.yaml` | explore_lite parameters |
| `use_sim_time` | `true` | use `/clock` |

```bash
ros2 launch rover_bringup sim.launch.py
ros2 launch rover_localization slam.launch.py
ros2 launch rover_navigation navigation.launch.py
ros2 launch rover_exploration explore.launch.py

ros2 topic pub --once /explore/resume std_msgs/msg/Bool "{data: false}"   # pause (true = resume)
```

The mission (`rover_mission`) pauses and resumes the exploration through `/explore/resume`. When
paused, explore_lite cancels every `navigate_to_pose` goal, other nodes' goals included, so the
mission waits for it to settle before sending its own.

📊 **Verified result** on `mars_full` (Docker, headless): "All frontiers traversed/tried out"
after 475 s simulated, 96.9 % of the arena known (the rest is the inside of rocks and walls); the
rover entered the ring and passed behind it; the "Failed to make progress" events were resolved
by Nav2's recoveries. The resulting map is `rover_localization/maps/mars_full`.
