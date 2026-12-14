# rover_interfaces

🤖 **Interfaces of the sampling mission ([`rover_mission`](../rover_mission/README.md)): Fra2mo ↔
Armando communication and the sample registry.** Constants (goal message, result messages,
phases, statuses) live in the interface files, so clients and servers share the same strings.

Dependencies: `geometry_msgs`, `rosidl_default_generators` (build), `rosidl_default_runtime`.

---

## 🎬 Action `PickPlaceSample` (Fra2mo → Armando)

Fra2mo requests the pick and place of one sample once the rover stands still with the sample in
the arm workspace. Server: `/armando_pick_place/pick_place_sample`.

| Part | Field / constant | Type | Meaning |
|---|---|---|---|
| Goal | `INITIALIZATION_MESSAGE` | constant | `"Sample pickup initialization"` |
| Goal | `message` | `string` | must equal `INITIALIZATION_MESSAGE`, otherwise the goal is rejected |
| Goal | `color` | `string` | `red`, `green`, `blue` or `yellow`: selects the detection and the compartment |
| Goal | `sample_pose` | `geometry_msgs/PoseStamped` | sample estimated by the mission, in `odom` (stamp 0 = latest TF) |
| Feedback | `phase` | `string` | current phase (below) |
| Result | `success` | `bool` | `true` only if the sample was deposited and the arm is in HOME |
| Result | `message` | `string` | `SUCCESS_MESSAGE` or `FAILURE_MESSAGE` |

🔢 **Phases, in execution order:** `leaving HOME` → `locating sample` → `locating marker` →
`grasping` → `depositing` → `returning HOME`. (The `.action` file declares `PHASE_GRASPING`
before `PHASE_LOCATING_MARKER`, but the server locates the marker before the grasp.)

📜 **Server rules:** a goal is rejected while another one runs or when its message is wrong;
cancel requests are always rejected (Armando always completes the sequence and ends in HOME).

---

## 🔔 Services

🔒 `ArmAtHome` and `BaseStopped` implement the **mutual exclusion**: Fra2mo moves only with the
arm in HOME, Armando leaves HOME only with the rover standing still.

| Service (server) | Part | Field | Type | Meaning |
|---|---|---|---|---|
| `ArmAtHome` (`/armando_pick_place/arm_at_home`, Fra2mo → Armando) | Response | `at_home` | `bool` | every arm joint within `home_tolerance` (0.05 rad) of the SRDF `home` |
| `BaseStopped` (`/fra2mo_mission/base_stopped`, Armando → Fra2mo) | Response | `stopped` | `bool` | odometry speeds below 0.01 m/s and 0.02 rad/s |
| `SetSampleStatus` (`/sample_registry/set_status`) | Request | `pose` | `geometry_msgs/PoseStamped` | where the sample is |
| | Request | `status` | `uint8` | `Sample.EXTRACTED` or `Sample.NOT_EXTRACTED` |
| | Response | `success` | `bool` | `false`: no sample near `pose` |

`SetSampleStatus` changes the registry sample **nearest to `pose`** within the deduplication
radius, without filtering by colour. Armando sets `EXTRACTED` after a deposit; Fra2mo sets
`NOT_EXTRACTED` when no approach pose is feasible.

---

## ✉️ Message `Sample`

A registry sample, published on `/sample_registry/samples` once per new sample or status change.

| Field | Type | Meaning |
|---|---|---|
| `id` | `uint32` | registry id |
| `color` | `string` | `red`, `green`, `blue` or `yellow` |
| `pose` | `geometry_msgs/PoseStamped` | mean of the estimates, in `odom` |
| `status` | `uint8` | `DETECTED` = 0, `EXTRACTED` = 1 (deposited), `NOT_EXTRACTED` = 2 |

The mission sets `NOT_EXTRACTED` only when no approach pose is feasible; every other failure
keeps the sample `DETECTED`. The comment next to `NOT_EXTRACTED` in `Sample.msg` ("approach or
pick failed") predates this rule.

---

## 💡 Usage

```bash
ros2 interface show rover_interfaces/action/PickPlaceSample
ros2 service call /armando_pick_place/arm_at_home rover_interfaces/srv/ArmAtHome
ros2 service call /fra2mo_mission/base_stopped rover_interfaces/srv/BaseStopped
ros2 topic echo /sample_registry/samples
```
