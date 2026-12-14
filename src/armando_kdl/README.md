# armando_kdl

🤖 **C++ library (no ROS node, no `rclcpp`) with the KDL model of the arm Armando (4 DoF): the
chain `armando_base_link → armando_tcp_link` and its joint-space dynamic model**, used by
[`armando_controller`](../armando_controller/README.md) for feedback linearization in torque.

The model is built from the `robot_description` of the whole rover (the arm is one branch of the
tree). Inverse kinematics and the position/orientation priority are **not** here: MoveIt handles
them in [`rover_manipulation`](../rover_manipulation/README.md).

---

## 🗂️ Layout

```text
armando_kdl/
├── CMakeLists.txt, package.xml        SHARED library exported as armando_kdl::armando_kdl
├── include/armando_kdl/kdl_robot.hpp  KDLRobot: chain, joint names and effort limits, M, C·qd, g, damping
└── src/kdl_robot.cpp
```

---

## 🧮 API

```cpp
#include "armando_kdl/kdl_robot.hpp"

// gravity is optional
armando_kdl::KDLRobot robot(urdf_xml, "armando_base_link", "armando_tcp_link");

// Stateless model: evaluated on any (q, qd), in chain order
armando_kdl::Dynamics d = robot.getDynamics(q, qd);  // M(q), C(q,qd)·qd, g(q), D·qd
robot.getNrJnts();
robot.getJntNames();
robot.getJntEffortLimits();
```

📐 Dynamic model (Siciliano, eq. 6.40–6.41): `M(q) qdd + C(q, qd) qd + g(q) + D qd = τ`

| Term | Source |
|---|---|
| M, C·qd, g | `KDL::ChainDynParam` (`JntToMass`, `JntToCoriolis`, `JntToGravity`): the dynamics is not re-implemented |
| D | viscous damping of the URDF joints (`<dynamics damping>`), not modelled by KDL |
| off-chain inertia | the branches leaving the chain (fingers, gripper actuator) are added to the segment they start from, so the model covers the whole arm |

---

## 🔧 Use from CMake and dependencies

```cmake
find_package(armando_kdl REQUIRED)
target_link_libraries(my_target armando_kdl::armando_kdl)
```

Dependencies: `orocos_kdl_vendor`, `kdl_parser`, `urdf`, `eigen` (no `rclcpp`).
