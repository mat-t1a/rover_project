# rover_navigation

🤖 **Nav2 for the rover, one YAML file and one launch file, with the official packages:** planner,
controller, behaviours, BT navigator, waypoint follower, velocity smoother and collision monitor.
It works with either mode of [`rover_localization`](../rover_localization/README.md) (live SLAM
map or AMCL on a saved map) and starts no map_server or AMCL itself. It exposes
`/navigate_to_pose`, `/follow_waypoints`, `/compute_path_to_pose`, `/spin`, `/backup` and
`/drive_on_heading`.

Dependencies: `nav2_bringup`, `nav2_controller`, `nav2_dwb_controller`, `nav2_planner`,
`nav2_navfn_planner`, `nav2_behaviors`, `nav2_bt_navigator`, `nav2_smoother`,
`nav2_velocity_smoother`, `nav2_waypoint_follower`, `nav2_collision_monitor`, `nav2_costmap_2d`,
`nav2_lifecycle_manager`, `nav2_rviz_plugins`, `rviz2`.

---

## 🗂️ Layout

```text
rover_navigation/
├── config/nav2_params.yaml        all Nav2 servers and the collision monitor
├── launch/navigation.launch.py    nav2_bringup navigation_launch.py + collision_monitor (+ RViz)
└── rviz/rover_navigation.rviz     nav2_default_view with /fra2mo/scan and the explore frontiers
```

---

## 🚗 Velocity chain

A single publisher on `/fra2mo/cmd_vel`:

```text
controller_server (DWB) → cmd_vel_nav → velocity_smoother → /cmd_vel → collision_monitor → /fra2mo/cmd_vel
behavior_server (Spin, BackUp, DriveOnHeading) ───────────→ /cmd_vel
```

The closed-loop spin of `rover_mission` also goes on `/cmd_vel`, through the collision monitor.
Use teleop only without Nav2 (no twist_mux).

---

## ⚙️ Configuration (`config/nav2_params.yaml`)

Based on the Robotics Lab class reference (DWB, NavFn, costmaps, inflation); sections missing
there come from the `nav2_bringup` Humble defaults. Every change for this rover is marked `ROVER`
in a comment, with the original value.

🧭 **Frames and topics:** base `fra2mo_base_footprint`, odometry `/fra2mo/odom`, scan
`/fra2mo/scan`; accelerations 1.0 (limits of `fra2mo_base_controller`).

📐 **Footprint:** one polygon for Fra2mo plus the container, with a bevelled front:

```text
[[0.12, 0.05], [0.085, 0.09], [0.04, 0.115], [-0.55, 0.115], [-0.55, -0.115], [0.04, -0.115], [0.085, -0.09], [0.12, -0.05]]
```

In HOME the arm points backwards with the TCP at x = −0.568 m; the rear edge plus
`footprint_padding` reaches x = −0.59 m, so the arm stays inside the padded footprint.

💡 **Main choices:**

| Key(s) | Value | Why |
|---|---|---|
| `footprint_padding` (both costmaps) | 0.04 (default 0.01) | margin for the 5 cm cells and the scan latency |
| DWB `critics` | `ObstacleFootprint` instead of `BaseObstacle` | a trajectory (in-place rotation included) is rejected if an **edge** of the footprint, not only the centre, touches lethal or unknown cells: container and arm do not hit rocks |
| `ObstacleFootprint.scale` | 0.1 (reference 0.02) | DWB prefers trajectories away from obstacles |
| `min_vel_x` | 0.0 | no reverse driving in DWB: backwards only with `BackUp` |
| `max_vel_x`, `max_vel_theta` | 0.4 m/s, 1.0 rad/s | speed limits (also the velocity smoother's `max_velocity`) |
| `xy_goal_tolerance` (goal checker and DWB) | 0.05 m (was 0.15) | the approach pose must be reached within a few cm; with 0.15 m the sample ended up outside the view of Armando's camera |
| `yaw_goal_tolerance` | 0.15 rad | |
| `cost_scaling_factor` (both costmaps) | 6.0 (reference 3.0) | inflation cost falls twice as fast: NavFn paths are not pushed too far, DWB does not crawl near rocks |
| `inflation_radius` | 0.5 m local, 0.55 m global | |
| voxel layers (both costmaps) | LiDAR + D435 cloud `/fra2mo/camera/points`, `min_obstacle_height` 0.015 m, `obstacle_max_range` 2.5 m | the D435 sees obstacles below the LiDAR plane (z = 0.215 m), the 3 cm samples included; a 2D layer would let LiDAR rays passing above a sample clear its cell |
| global costmap `always_send_full_costmap` | `True` | late subscribers (RViz, the mission) get the full costmap |
| SimpleProgressChecker | 0.5 m in 10 s | |
| planner | `nav2_navfn_planner/NavfnPlanner` (Dijkstra), `allow_unknown: true` | plans through unknown space during exploration |

🛡️ **Collision monitor:** only `slowdown` polygons, which reduce the command but never zero it:
the rover slows near obstacles and keeps moving; avoiding them is DWB's job on the costmaps.
Sources: the LiDAR and the D435 cloud above 1.5 cm (so it also slows near samples).

| Polygon | Area | Factor |
|---|---|---|
| `PolygonSlowNear` | about 0.1 m around the footprint | 0.5 × command |
| `PolygonSlowFar` | 0.38 m ahead, 0.2 m behind, 0.28 m at the sides | 0.8 × command |

No `stop` or `approach` polygons: both can zero the command (verified: with `approach` the rover
stood still next to a rock while DWB commanded 0.4 m/s).

---

## 🚀 Launch: navigation.launch.py

| Argument | Default | Meaning |
|---|---|---|
| `params_file` | `config/nav2_params.yaml` | Nav2 parameters |
| `use_sim_time` | `true` | use `/clock` |
| `autostart` | `true` | activate the lifecycle nodes at start |
| `rviz` | `false` | start RViz with `rviz/rover_navigation.rviz` |

It starts `nav2_bringup/navigation_launch.py` (controller, smoother, planner, behavior,
bt_navigator, waypoint_follower, velocity_smoother, `lifecycle_manager_navigation`) and
`collision_monitor` with its own lifecycle manager. The simulation and one localization mode must
be running first:

```bash
ros2 launch rover_bringup sim.launch.py
ros2 launch rover_localization slam.launch.py          # or amcl.launch.py
ros2 launch rover_navigation navigation.launch.py rviz:=true
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0}, orientation: {w: 1.0}}}}"
```
