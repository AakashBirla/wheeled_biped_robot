# Model formats: URDF, Xacro, ros2_control, USD, MJCF

Every format is generated from the same data, so they cannot drift:
- `robot_params.py` holds frames, limits and actuators;
- `mass_properties.json` holds the CAD-integrated inertia;
- `collision_primitives.json` holds the collision primitives.

`scripts/validate_robot.py` checks that they agree, and fails on any mismatch.

| File | Generator | Units | Verified by |
|---|---|---|---|
| `urdf/wheeled_biped.urdf` (ROS, `package://` meshes, ros2_control) | `generate_urdf.py` | SI | `check_urdf` (urdfdom), validate_robot |
| `urdf/wheeled_biped_isaac.urdf` (relative mesh paths, no ros2_control) | `generate_urdf.py` | SI | `check_urdf`, validate_robot |
| `urdf/wheeled_biped.urdf.xacro` + `wheeled_biped.ros2_control.xacro` | `generate_urdf.py` | SI | `xacro` expansion == URDF (joints, limits, inertials) |
| `config/ros2_controllers.yaml`, `config/joint_limits.yaml` | `generate_urdf.py` | SI | ros2_control mock launch: 3 controllers active |
| `usd/wheeled_biped.usda` / `.usd` (binary crate) | `generate_usd.py` (OpenUSD) | m, kg, s; angles in degrees per UsdPhysics | validate_robot (OpenUSD); Isaac `validation.py` |
| `usd/wb8_test_scene.usda` | `generate_usd.py` | — | validate_robot |
| `validation/mjcf/wheeled_biped.xml` | `generate_urdf.py` | SI | MuJoCo harness, 14/14 |

## 1. URDF structure

```
base_link (1.811 kg: chassis, torso, electronics, battery, both hip-roll actuators)
├── imu_link                          fixed, BMI088 location (−34, 0, 41) mm
├── left_hip_link   ← left_hip_roll_joint   revolute +X  [−0.12, 0.42]   origin (−43,  53, 0) mm
│   └── left_thigh_link ← left_hip_pitch_joint revolute +Y [−1.75, 0.85] origin ( 43,  30, 0) mm
│       └── left_shin_link ← left_knee_joint   revolute +Y [0, 2.45]     origin (  0, −46, −100) mm
│           └── left_wheel_link ← left_wheel_joint continuous +Y          origin (  0, 37.9, −100) mm
└── right_hip_link  ← right_hip_roll_joint  revolute +X  [−0.42, 0.12]   (y mirrored)
    └── … (mirror of the left chain)
```

**Link contents:**
- **Inertials:** mass, COM and the full 6-element inertia tensor from CAD. There are no placeholder inertias.
- **Visuals:** one `<visual>` per CAD component (83 STL files in `meshes/visual/components/`), each with its material colour.
- **Collisions:** primitives (boxes, cylinders) chosen per link to bound the real geometry. The wheel is an exact cylinder (Ø70 × 28). `meshes/collision/<link>.stl` holds the same primitives as meshes for tools that need one.

**Joints:**
- `<limit effort velocity>` = actuator peak torque and no-load speed [DS].
- `<dynamics damping friction>` = gearbox viscous and Coulomb friction [ASM].
- `<transmission>` blocks are included for the ROS 1-style tooling.

**Xacro arguments:** `mesh_prefix`, `use_ros2_control`, `leg_effort`, `leg_velocity`, `wheel_effort`, `wheel_velocity`, `hw_plugin` (ros2_control).

**ros2_control interfaces:**

| Joints | Command interfaces | State interfaces |
|---|---|---|
| Legs | position, effort | position, velocity, effort |
| Wheels | velocity, effort | position, velocity, effort |
| IMU sensor | — | orientation, angular velocity, linear acceleration |

The plugin is `mock_components/GenericSystem`. Swap it for your Damiao CAN hardware interface.

**Try it** (ROS 2 Jazzy):

```bash
mkdir -p ~/wb8_ws/src && ln -s <WB8> ~/wb8_ws/src/wheeled_biped_description
cd ~/wb8_ws && colcon build --symlink-install && source install/setup.bash
check_urdf <WB8>/urdf/wheeled_biped.urdf
ros2 launch wheeled_biped_description display.launch.py          # RViz + joint sliders
ros2 launch wheeled_biped_description mock_control.launch.py     # controller_manager + 3 controllers
ros2 control list_controllers
```

## 2. USD configuration (`usd/wheeled_biped.usd[a]`)

```
/wheeled_biped                     Xform  (defaultPrim)
    apiSchemas: PhysicsArticulationRootAPI, PhysxArticulationAPI
    physxArticulation: enabledSelfCollisions=1, solverPositionIterationCount=8,
                       solverVelocityIterationCount=1, sleepThreshold=0.005, stabilizationThreshold=0.001
  /looks/mat_*                     UsdPreviewSurface materials (visual colours)
  /physics_materials/wheel_tyre    PhysicsMaterialAPI + PhysxMaterialAPI  μs 1.0, μd 0.9, e 0, combine=multiply
  /physics_materials/body_shell    μs 0.6, μd 0.5
  /<link> × 9                      Xform at its zero-pose world transform
      apiSchemas: PhysicsRigidBodyAPI, PhysxRigidBodyAPI, PhysicsMassAPI
      physics:mass, centerOfMass, diagonalInertia, principalAxes (eigen-decomposition of the CAD tensor)
      /visuals/<component>         Mesh (displayColor + material binding), purpose=default
      /collisions/<primitive>      Cube (scaled) or Cylinder (axis) with CollisionAPI + PhysxCollisionAPI
                                   (contactOffset 2 mm, restOffset 0), purpose=guide, physics material bound
  /base_link/imu_link              Xform marking the IMU frame
  /joints/<joint> × 8              PhysicsRevoluteJoint, body0/body1, localPos0/1, axis X|Y,
                                   lower/upperLimit [deg] (wheels: none),
                                   DriveAPI:angular (type force, stiffness/damping in N·m/deg, maxForce = peak torque,
                                   targetPosition = stand pose [deg]),
                                   PhysxJointAPI (maxJointVelocity [deg/s], armature, jointFriction 0),
                                   PhysicsJointStateAPI:angular (initial position = stand pose)
```

**Conventions:**
- The stage is Z-up, `metersPerUnit = 1`, `kilogramsPerUnit = 1`.
- Angular drive gains are stored **per degree**, as UsdPhysics requires: K [N·m/rad] × π/180.
- Joint friction in USD is 0 because Isaac Lab's actuator config applies the Coulomb and viscous friction (`friction`, `viscous_friction`). This avoids double counting.
- The `.usd` is the binary crate export of the same stage. It is used by `WB8_CFG` because it loads faster.

**Validated offline** with OpenUSD 26.11:
- opens;
- the API schemas are present;
- 9 bodies with MassAPI;
- principalAxes × diagonalInertia reproduces the CAD tensor (max relative error 1e-7);
- 8 joints with valid bodies, limits, drives and PhysX APIs;
- collision APIs are present;
- `.usd` and `.usda` hold identical prim data.

## 3. MJCF (validation only)

`validation/mjcf/wheeled_biped.xml`:
- the same tree with a `freejoint`;
- `fullinertia` from CAD;
- the same collision primitives, plus visual meshes in group 1;
- `motor` actuators with ctrlrange = peak torque;
- joint armature, damping and frictionloss from `robot_params`;
- contact excludes between parent/child pairs, so self-collision is otherwise active;
- an IMU site with framequat, gyro and accelerometer;
- a `stand` keyframe;
- timestep 2.5 ms, implicitfast integrator, elliptic friction cones.
