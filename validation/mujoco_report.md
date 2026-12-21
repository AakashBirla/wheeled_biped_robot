# MuJoCo physics validation report

Engine: MuJoCo 4.2.0. Model: `validation/mjcf/wheeled_biped.xml`, generated from the same data as the URDF and USD.

**14 / 14 tests passed.**

Tests T05–T10 use a classical WIP-LQR *test* controller (`scripts/balance_controller.py`). They show the model supports balance-related motion. They do **not** validate an RL policy or PhysX behaviour.

| Test | Result | Metrics |
|---|---|---|
| T01 structure: 8 actuated hinge DOF + floating base, names, limits, mass | PASS | n_hinge=8, nu=8, nv=14, total_mass_kg=4.372, limits_ok=True |
| T02 forward kinematics: MJCF == CAD kinematics (200 random configs) | PASS | max_error=6.661e-16 |
| T03 gravity: free-fall acceleration of the floating base | PASS | measured_m_s2=-9.81 |
| T04 ground contact: normal force == m*g, wheels are the only contacts | PASS | sum_normal_N=42.89, weight_N=42.89, contacts=['left_wheel_link_wheel', 'right_wheel_link_wheel'] |
| T05 balance hold 10 s at stand pose (classical LQR test controller) | PASS | base_height_m=0.1981, expected_m=0.1998, pitch_rms_deg=0.03888, x_drift_m=0.0909 |
| T06 disturbance: 0.8 N*s forward push recovered | PASS | peak_dev_deg=5.585, final_dev_deg=1.453 |
| T07 forward drive: v_cmd 0.5 m/s while balancing | PASS | measured_m_s=0.5183 |
| T08 differential steering: yaw-rate cmd 1.0 rad/s (left wheel back, right fwd) | PASS | measured_rad_s=0.9731 |
| T09 stand -> crouch -> stand while balancing | PASS | base_height_crouch_m=0.1128, expected_m=0.1167, final_height_m=0.1981 |
| T10 hip-roll actuation (both legs +-0.10 rad, 0.5 Hz) while balancing -> body roll | PASS | body_roll_amp_deg=1.809 |
| T11 leg joint PD tracking (fixed base, +0.3 rad steps, gravity loaded) | PASS | worst_error_rad=0.009303 |
| T12 wheel rotation & differential (fixed base: L +20, R -20 rad/s) | PASS | left_rad_s=20, right_rad_s=-20, wheel_axis_world=[0.0, 1.0, -0.002] |
| T13 joint limits hold against peak actuator torque | PASS | worst_overshoot_rad=0.00322 |
| T14 IMU outputs (accelerometer ~ +g, gyro ~ 0 at balance, unit quaternion) | PASS | acc=[-0.307, -0.0, 9.805], gyro=[0.0, 0.0006, 0.0], quat_wxyz=[0.9999, -0.0, 0.0155, 0.0] |

![dynamic tests](plots/mujoco_dynamic_tests.png)
