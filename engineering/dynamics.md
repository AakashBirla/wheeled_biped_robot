# Robot dynamic model

All quantities are SI. Numbers come from `cad/parameters/mass_properties.json` through `scripts/balance_controller.py` and `scripts/motor_sizing.py`.

## 1. Full multibody model (what the simulators integrate)

WB-8 is a floating-base tree with 9 rigid bodies and 8 revolute DOF, so n_q = 7 + 8 and n_v = 6 + 8 = 14:

```
M(q) v̇ + C(q, v) v + g(q) = Sᵀ τ + Σ_c J_c(q)ᵀ λ_c + τ_friction(v)
```

- **v** is the base twist (6) plus the joint rates (8).
- **S** = [0₈ₓ₆ I₈] selects the actuated joints.
- **M(q)** is built from the 9 link inertias in `mass_properties.md`, plus the joint **armature** (reflected rotor inertia J_r·N²) on the diagonal:
  - legs: 1.6 × 10⁻³ kg·m²
  - wheels: 2.94 × 10⁻⁴ kg·m²
  - both are estimates **[ASM]**.
- **τ_friction** per joint is viscous + Coulomb, both **[ASM]**:
  - legs: 0.05 N·m·s/rad and 0.08 N·m
  - wheels: 0.01 N·m·s/rad and 0.02 N·m
  - Identify them on hardware with a spin-down test.
- **Contacts:** wheel–ground (tyre μ_s = 1.0 / μ_d = 0.9, ground μ = 1.0, multiply combine), plus self-collision between non-adjacent links.
- **Actuators** (Isaac Lab):
  - **implicit PD** (default): τ = K_p(q* − q) + K_d(q̇* − q̇) + τ_ff, clipped to the peak torque. Legs K_p = 40 N·m/rad, K_d = 1.0 N·m·s/rad. Wheels K_p = 0, K_d = 0.3 (velocity servo), or 0 / 0 in effort mode.
  - **DC-motor**: torque–speed envelope (motor_sizing.md §6).
- **Integration:**
  - PhysX TGS at 200 Hz (dt = 5 ms), 8 position and 1 velocity solver iterations, policy at 50 Hz.
  - MuJoCo (validation) uses implicitfast at 400 Hz.

## 2. Reduced sagittal model: wheeled inverted pendulum (WIP)

With the legs held at a pose, the body (8 links) is one rigid pendulum on the wheel axle. Let x be the axle position, θ the lean of the axle→COM line from vertical (+ forward), and τ the total wheel torque (+Y):

```
a ẍ + b cosθ θ̈ − b sinθ θ̇² = τ / r
b cosθ ẍ + c θ̈ − b g sinθ   = −τ
a = m_w + M_b + I_w / r²,   b = M_b l,   c = I_b + M_b l²
```

| Parameter | Stand (hip −0.6, knee 1.2) | Crouch (hip −1.15, knee 2.3) |
|---|---|---|
| Body mass M_b (excluding wheels) | 4.141 kg | 4.141 kg |
| Wheel mass m_w (both) | 0.231 kg | 0.231 kg |
| Axle → body-COM distance l | 0.1283 m | 0.0626 m |
| Body pitch inertia about its COM, I_b | 0.0246 kg·m² | 0.0200 kg·m² |
| Wheel inertia (both, about axle) I_w | 1.39 × 10⁻⁴ kg·m² | same |
| Wheel radius r | 0.035 m | 0.035 m |
| Base pitch at equilibrium | +0.057 rad (+3.27°) | −0.004 rad |
| a / b / c | 4.486 / 0.531 / 0.0928 | 4.486 / 0.259 / 0.0363 |
| Open-loop unstable pole | **+13.2 s⁻¹** (doubling time 52 ms) | +10.9 s⁻¹ (63 ms) |

Linearised about θ = 0 with state s = [x, θ, ẋ, θ̇]:

```
ṡ = A s + B τ,      [ẍ θ̈]ᵀ = M⁻¹ ([0, b g θ]ᵀ + [1/r, −1]ᵀ τ),    M = [[a, b], [b, c]]
```

**Control implications:**
- The 13 s⁻¹ unstable pole sets the minimum control bandwidth. At a 50 Hz policy rate (20 ms), the time constant is 76 ms, i.e. 3.8 control periods. That is feasible for an RL policy, but leaves little latency margin. Keep end-to-end policy latency ≤ 10 ms on hardware (IMU → Teensy → Pi → Teensy → CAN).
- Crouching halves l and slows the unstable mode. Standing tall is the hardest case to balance.
- **Torque headroom:** the LQR test controller peaks below 1.3 N·m per wheel for a 0.8 N·s push and 0.5 m/s steps, against the 3.0 N·m peak per wheel. Speed: 0.5 m/s is about 14 rad/s at the wheel, 30 % of the 48 rad/s no-load speed.

## 3. Lateral (roll) and yaw dynamics

- **Yaw:** a differential wheel torque Δτ gives ψ̈ ≈ (Δτ / r)·(d/2) / I_zz. The track d is 0.198 m and the whole-body I_zz is 0.0228 kg·m² (stand). Tyre scrubbing is small for 28 mm wide tyres. Turning at 1 rad/s needs only friction-level torque, which the test controller confirmed in MuJoCo. The Isaac harness repeats this test but has not been run here.
- **Roll:** with both wheels on the ground the robot is statically stable in roll. The support half-width is 99 mm against a COM height of 156 mm, giving a tip-over angle of atan(99/156) = 32° on a slope, or a lateral acceleration of 0.63 g. The hip-roll joints shift the body over the wheels: ±0.1 rad of roll actuation produced 1.8° of body roll in simulation.

## 4. Classical test controller (validation equipment only)

`scripts/balance_controller.py`, **not a deliverable policy**:
- Continuous LQR on the WIP model with Q = diag(40, 150, 20, 3), R = 4. Stand-pose gain: K = [−3.16, −12.15, −3.76, −1.63]. Closed-loop poles: −138.8, −7.1 and −1.85 ± 0.36j.
- Wheel-friction feed-forward compensates the joint friction model in §1.
- A yaw-rate PI loop adds a differential torque.
- For crouching, K and the equilibrium pitch are blended between the stand and crouch designs (gain scheduling).
- It runs at 400 Hz (MuJoCo) and is **re-verified at 200 Hz**. With a 0.8 N·s push at 200 Hz: peak lean 10°, 0.49 m/s tracked, 0.98 rad/s yaw.

| MuJoCo results (`validation/mujoco_report.md`) | Value |
|---|---|
| Balance hold 10 s, pitch RMS | 0.04° |
| Ground reaction = m·g | 42.89 N vs 42.89 N |
| Push 0.8 N·s | peak deviation 5.6°, recovered |
| v_cmd 0.5 m/s | 0.518 m/s |
| Yaw-rate command 1.0 rad/s | 0.973 rad/s |
| Stand → crouch → stand | crouch base height 112.8 mm (target 116.7; the difference is gravity sag of the K_p = 40 PD) |

The equilibrium in simulation (≈ 1.8° base pitch) differs from the rigid CAD prediction (3.27°). Under gravity the leg PD sags about 0.03 rad at the knee, which moves the COM. The integral-like x-position state absorbs this. A policy will have to learn the same offset, so **randomise PD gains and link masses ±10 %** during training.

## 5. Simulation parameters (shared by USD, Isaac Lab cfg and MJCF)

| Parameter | Value | Where |
|---|---|---|
| Physics dt | 0.005 s (200 Hz) | `robot_params.PHYSICS["sim_dt"]`, env `sim.dt` |
| Policy decimation | 4 (50 Hz) | `WB8EnvCfg.decimation` |
| Solver iterations (position / velocity) | 8 / 1 | PhysxArticulationCfg |
| Contact offset / rest offset | 2 mm / 0 | PhysxCollisionAPI |
| Tyre friction (static / dynamic) | 1.0 / 0.9 [ASM] | physics material `wheel_tyre` |
| Body friction | 0.6 / 0.5 [ASM] | `body_shell` |
| Ground | 1.0 / 1.0, multiply | `GROUND_MATERIAL` |
| Self-collision | enabled | USD + cfg |
| Gravity | (0, 0, −9.81) m/s² | |

## 6. Sim-to-real checklist

Measure on the hardware, then update `robot_params.py` and regenerate:
1. Real masses, by weighing every printed part.
2. Joint friction and armature, by spin-down and a current-step test.
3. The actuator torque–speed curve, on a dynamometer.
4. IMU noise, bias and latency.
5. CAN round-trip latency at 500 Hz.
6. Tyre friction on the target floor, by tilt test.

Use these values as the centre of domain-randomisation ranges.
