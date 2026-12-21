# Safety considerations

WB-8 has:
- a 4.4 kg moving mass;
- 7 N·m actuators that can pinch fingers at the knee and hip;
- a 60 Wh lithium-ion pack;
- learned (unverified) control.

Treat every new policy as untrusted.

## 1. Mechanical

| Hazard | Mitigation |
|---|---|
| Finger pinch at knee / hip (7 N·m peak at about 30 mm gives about 230 N) | Joint covers (printed). Firmware torque limits during testing (start at 2 N·m). Never hold the legs while the drivers are enabled. |
| Fall / tip-over (body hits the floor at up to about 2 m/s) | Test on a tether or with a safety strap. Use a soft floor mat for early policies. Firmware "crouch and disable" on tilt > 45°. |
| Runaway (wheels up to 1.7 m/s no-load) | Clear 3 × 3 m test area. E-stop within reach. Velocity limits in firmware. Heartbeat watchdog of 100 ms. |
| Self-collision of the legs | Enforce the contact-free envelope: knee ≤ f(hip pitch) from `validation/asset_validation.json` → `self_collision.knee_max_vs_hip`. Clamp targets in firmware. Also active in simulation. |
| Loose fasteners from vibration | Loctite 243, torque 0.9 N·m. Re-check after 30 min. |

## 2. Electrical and battery

| Hazard | Mitigation |
|---|---|
| Li-ion short circuit / fire | BMS with OC/SC protection. F0 30 A main fuse within 50 mm of the pack. Insulated nickel strips. No exposed cell terminals. Store and charge on a fire-safe surface. |
| Over-charge / driver over-voltage | Charge to **4.00 V/cell (24.0 V)** only. The Damiao driver's absolute maximum is unpublished. Use a CC/CV charger set to 24.0 V / 2 A. Never charge unattended. |
| Over-discharge | Firmware warns at 20.4 V and does a controlled shutdown at 19.2 V. BMS cutoff at 2.8–3.0 V/cell. |
| Regenerative over-voltage | 28 V TVS + 470 µF. The pack is never full above 24.0 V, so it can always absorb regen. Firmware deceleration-current limit. |
| Connector arcing on plug-in | Anti-spark switch; XT60 with keyed polarity. |
| Thermal overload | Temperature monitoring of motors (CAN) and pack (NTC). Derate at 70 °C, disable at 85 °C motors / 60 °C pack (check the motor limits against the Damiao manual). |

## 3. Emergency stop

- A Schneider ZB2BS54C mushroom e-stop (turn-to-release) sits on top of the hoop, reachable from any side.
- Its **NC** contact is in series with the anti-spark switch's latch loop. Pressing it removes **all actuator power in hardware**, independent of software.
- Its **NO** contact goes to Teensy pin 4. Firmware disables the drivers (CAN "disable" frames) so they do not jump on re-power, and requires a deliberate re-arm.
- In the default wiring, the 5 V buck (F3) sits downstream of the switch, so **logic power drops too**: "everything off". If you want logging to continue through an e-stop, feed the buck from before the switch through its own fuse. The actuators are de-energised either way.
- Test the e-stop before every session.

## 4. Software safety layers (Teensy, 500 Hz)

1. Per-joint position, velocity and torque limits, using the URDF limits minus a 0.05 rad margin.
2. The coupled self-collision envelope (above).
3. Tilt > 45° or base acceleration > 4 g: crouch, then disable.
4. Policy heartbeat timeout of 100 ms: hold a damped crouch, then disable after 2 s.
5. Command rate limiting of 0.5 rad per policy step on leg targets.
6. Battery and temperature limits (above).

## 5. Sim-to-real procedure for a new policy

1. The policy must pass `scripts/run_env.py` with zero terminations over 1000 episodes, with domain randomisation ON.
2. Replay it in the MuJoCo harness model (a different physics engine) to check robustness to engine differences.
3. Hardware stage 1: robot on a stand, wheels off the ground, policy running, torque limit 2 N·m.
4. Hardware stage 2: tethered, full torque, operator on the e-stop.
5. Free operation only after stage 2 passes 10 consecutive minutes.

**Simulation success ≠ hardware safety.** Asset validation shows the model is well-formed. It does not show any policy is safe.
