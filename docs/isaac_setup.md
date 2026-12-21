# Isaac Sim 6.2 / Isaac Lab 3.0: setup, import, validation and RL integration

> **Status:** every Isaac-side script here was written against the **Isaac Lab 3.0.0 source** (tag `v3.0.0`, `VERSION` = 3.0.0, which pins `isaacsim[all,extscache]==6.2.0.0`), and every API call was checked in that source.
>
> They were **not executed on the authoring machine**, which has an Intel iGPU and no NVIDIA GPU, so Isaac Sim cannot start there. The USD asset itself *was* validated offline with OpenUSD (`validation/asset_validation.md`). The same physical model was exercised in MuJoCo (`validation/mujoco_report.md`), and the Isaac-side harness maths was self-tested (`scripts/selftest_isaac_utils.py`). Run the three Isaac commands in §4 on your workstation first.

## 1. Version compatibility (verified against official sources)

| Item | Value | Source |
|---|---|---|
| Isaac Lab | **3.0.0** (GA) | IsaacLab repo `VERSION`, release notes |
| Isaac Sim | **6.2** (`isaacsim[all,extscache]==6.2.0.0`) | IsaacLab `pyproject.toml` pin |
| Python | 3.12 | Isaac Lab installation guide |
| PyTorch | CUDA 13.0 build (installed by Isaac Lab) | installation guide |
| OS | **Windows 11 x86_64 (native, `isaaclab.bat`)**, Ubuntu 22.04+ x86_64 | installation guide |
| NVIDIA driver (minimum, Isaac Lab) | 580.65.06+ (Linux), 580.88+ (Windows) | installation guide |
| NVIDIA driver (Isaac Sim 6.2 tested) | 595.58.03 (Linux), 595.97 (Windows) | Isaac Sim 6.2 requirements page (checked during design) |
| Isaac Sim workstation minimum | 32 GB RAM, 16 GB VRAM, RTX GPU, GLIBC ≥ 2.35 | installation guide |
| Newer release | Isaac Lab 3.1.0 + Isaac Sim 6.3 (renames `isaaclab_physx` → `isaaclab_isaacsim`, removes the deprecated `effort_limit*` names) | release notes. This package targets **3.0**; see §8 for porting. |

**Your workstation** (RTX 5090 32 GB, Core Ultra 9 285K, 64 GB, Windows 11):
- It meets or exceeds every stated requirement.
- The RTX 5090 is Blackwell, compute capability 12.0, above the 7.5 minimum.
- It is **not named explicitly** in the Isaac Sim GPU table I could access, so mark it **UNVERIFIED but expected to work**.
- Use the current production driver, ≥ 595.97 on Windows.

## 2. Install (Windows 11)

Run in PowerShell. First, enable long paths once, in an **elevated** PowerShell:

```powershell
New-ItemProperty -Path "HKLM:\SYSTEM\CurrentControlSet\Control\FileSystem" -Name "LongPathsEnabled" -Value 1 -PropertyType DWORD -Force
```

Then, in a normal PowerShell:

```powershell
git clone --branch v3.0.0 https://github.com/isaac-sim/IsaacLab.git
cd IsaacLab
uv venv --python 3.12 --seed env_isaaclab      # or: conda create -n env_isaaclab python=3.12
env_isaaclab\Scripts\activate
uv pip install --upgrade pip
isaaclab.bat -i "isaacsim,visualizer[kit]"       # core + Isaac Sim 6.2 pip package + Kit viewer
```

The first Isaac Sim start compiles shaders and can take 10+ minutes. Accept the EULA prompt.

## 3. Install (Ubuntu 22.04 / 24.04)

```bash
sudo apt install python3.12-dev libgl1-mesa-dev libx11-dev libxcursor-dev libxrandr-dev libxinerama-dev libxi-dev
git clone --branch v3.0.0 https://github.com/isaac-sim/IsaacLab.git && cd IsaacLab
uv venv --python 3.12 --seed env_isaaclab && source env_isaaclab/bin/activate
uv pip install --upgrade pip
./isaaclab.sh -i "isaacsim,visualizer[kit]"
```

Note: a plain `./isaaclab.sh -i` installs Newton and the RL libraries but **not** Isaac Sim. WB-8's scripts default to **PhysX** (the `SimulationCfg.physics=None` default resolves to PhysX), which needs the `isaacsim` selector.

## 4. Validate and spawn WB-8

Copy or clone `wheeled_biped_robot/` anywhere. Below, `<WB8>` is its absolute path; on Windows, replace `./isaaclab.sh` with `isaaclab.bat`.

```bash
# 1) the 14 asset checks (headless)          -> validation/isaac_validation.md
./isaaclab.sh -p <WB8>/isaac_lab/validation.py
# 2) non-RL articulation harness              -> validation/isaac_articulation_tests.md + plot
./isaaclab.sh -p <WB8>/scripts/test_articulation.py
# 3) look at it
./isaaclab.sh -p <WB8>/scripts/spawn_robot.py --viz kit --balance              # stands on its wheels (LQR test ctrl)
./isaaclab.sh -p <WB8>/scripts/spawn_robot.py --viz kit --fixed_base --sweep   # hang it and sweep all 8 DOF
# 4) regenerate the summary page with the Isaac results (any Python with numpy)
python <WB8>/scripts/generate_docs.py
```

**Options:**
- `--physics newton_mjwarp` tries the Newton backend.
- `--device cpu` runs PhysX on the CPU.
- `--num_envs` scales the batch.

The spawn script prints, for the articulation:
- joint order and per-joint position, velocity and effort limits;
- body names and masses;
- actuator groups.

**What to compare.** `isaac_articulation_tests.md` should match `validation/mujoco_report.md` within engine tolerances:
- stand height ±10 mm;
- v = 0.5 ± 0.075 m/s;
- yaw rate = 1 ± 0.15 rad/s.

If a check fails, the report states which quantity and by how much.

### Opening the asset in the Isaac Sim GUI (no Isaac Lab)

1. Open `usd/wb8_test_scene.usda`. It has a ground plane, a PhysicsScene (TGS, 200 Hz) and a dome light. The robot is referenced 10 mm above the ground for its straight-leg pose; the link transforms are authored at q = 0, while the joint drives and joint states hold the stand pose.
2. Press **Play**. The robot is passive, so it will fall over. A wheeled biped cannot stand without a controller.
3. Inspect it:
   - *Physics Inspector* shows joints and limits.
   - *Window ▸ Simulation ▸ Physics Debug* shows the collision primitives.
   - Each link's *Property* panel shows mass and inertia.

### Alternative: convert the URDF with NVIDIA's importer

```bash
./isaaclab.sh -p <WB8>/scripts/import_usd.py            # -> usd/converted/...
./isaaclab.sh -p <WB8>/scripts/spawn_robot.py --usd <path printed by import_usd.py> --viz kit
```

`WB8_URDF_CFG` in `isaac_lab/robot_cfg.py` does the same conversion on the fly.

## 5. What the Isaac Lab package provides

| File | Content |
|---|---|
| `isaac_lab/robot_cfg.py` | `WB8_CFG` (native USD, implicit PD actuators), `WB8_DCMOTOR_CFG`, `WB8_URDF_CFG`; initial root pose and joint positions; rigid-body and articulation physics (PhysX + Newton fragments, self-collision on) |
| `isaac_lab/actuator_cfg.py` | Actuator groups `legs` and `wheels`, implicit or DC-motor, every number from Damiao datasheets; armature, Coulomb and viscous friction |
| `isaac_lab/scene_cfg.py` | `WB8SceneCfg`: plane terrain + ground material, robot, `ImuCfg` (gyro, accelerometer) and `PvaCfg` (attitude, projected gravity) at the BMI088 location, `ContactSensorCfg` on all links, dome light. `WB8TestSceneCfg` adds a fixed-base twin. |
| `isaac_lab/environment_cfg.py` | `WB8EnvCfg` / `WB8Env` (`DirectRLEnv`), gym id **`WB8-Direct-v0`**: action mapping, observation assembly, commands, terminations, resets with noise. **The reward is yours** (`_get_rewards` returns 0). |
| `isaac_lab/interfaces.py` | The framework-free action/observation contract, also importable on the robot |
| `isaac_lab/validation.py` | The 14 runtime checks |
| `isaac_lab/test_utils.py` | Shared helpers: quaternion maths, FK, balance loop, report writer |
| `scripts/spawn_robot.py`, `scripts/test_articulation.py`, `scripts/run_env.py`, `scripts/import_usd.py` | Runners |

Physics settings: dt = 5 ms (200 Hz), decimation 4 (50 Hz policy), solver iterations 8/1, ground μ = 1.0, tyre μ = 1.0/0.9, gravity −9.81 ẑ.

## 6. Action space (8, normalised to [−1, 1])

| idx | Joint | Mode | Mapping | Position limits [rad] | Velocity limit [rad/s] | Effort limit [N·m] |
|---|---|---|---|---|---|---|
| 0 | left_hip_roll_joint | position | q* = q₀ + 0.30·a | −0.12 … 0.42 | 20.94 | 7.0 |
| 1 | left_hip_pitch_joint | position | q* = q₀ + 1.00·a | −1.75 … 0.85 | 20.94 | 7.0 |
| 2 | left_knee_joint | position | q* = q₀ + 1.20·a | 0 … 2.45 | 20.94 | 7.0 |
| 3 | left_wheel_joint | velocity (or effort) | ω* = 40·a rad/s (or τ = 3.0·a N·m) | continuous | 48.17 | 3.0 |
| 4 | right_hip_roll_joint | position | q* = q₀ + 0.30·a | −0.42 … 0.12 | 20.94 | 7.0 |
| 5 | right_hip_pitch_joint | position | q* = q₀ + 1.00·a | −1.75 … 0.85 | 20.94 | 7.0 |
| 6 | right_knee_joint | position | q* = q₀ + 1.20·a | 0 … 2.45 | 20.94 | 7.0 |
| 7 | right_wheel_joint | velocity (or effort) | ω* = 40·a | continuous | 48.17 | 3.0 |

**Mapping details:**
- q₀ is the stand pose: roll 0, hip pitch −0.6, knee 1.2.
- Position targets are clipped to the soft limits (95 % of the hard range).
- The joint PD runs at 200 Hz: legs K_p = 40, K_d = 1.0; wheels K_d = 0.3 in velocity mode.
- Set `wheel_control_mode = "effort"` for torque control of the wheels. Recommended for balance: it gives the policy direct access to the WIP input. Wheel drive gains are then 0.
- **Joint ordering is by name.** The env resolves indices with `find_joints(JOINT_ORDER, preserve_order=True)`, so the action order above holds regardless of the USD's internal order.

## 7. Observation space

### Policy observations (31; all available on the real robot)

| idx | Term | Dim | Units | Scale | Source |
|---|---|---|---|---|---|
| 0–2 | base_ang_vel | 3 | rad/s | 0.25 | IMU gyroscope (`imu.ang_vel_b`) |
| 3–5 | projected_gravity | 3 | – (unit vector) | 1.0 | attitude estimate (`pva.projected_gravity_b`) |
| 6–8 | commands | 3 | m/s, rad/s, m | 1.0 | v_x, ω_z, base-height command |
| 9–14 | leg_joint_pos | 6 | rad, relative to q₀ | 1.0 | encoders |
| 15–20 | leg_joint_vel | 6 | rad/s | 0.05 | encoders |
| 21–22 | wheel_joint_vel | 2 | rad/s | 0.05 | encoders |
| 23–30 | last_action | 8 | – | 1.0 | previous action |

### Critic / privileged observations (48 = policy + 17)

| Term | Dim | Units | Scale |
|---|---|---|---|
| base_lin_vel | 3 | m/s | 2.0 |
| base_height | 1 | m | 5.0 |
| base_lin_acc | 3 | m/s² | 0.1 |
| joint_effort | 8 | N·m | 0.2 |
| wheel_contact | 2 | 0/1 | 1.0 |

### Other registered terms

These cover every observation the requirement lists:
- `base_quat` (4): IMU orientation, xyzw
- `root_pose` (7)

Add any term by name to `WB8EnvCfg.policy_obs_terms` / `critic_obs_terms`; the dimensions update automatically. Normalisation is a fixed scale and clip per term (`interfaces.OBS_TERMS`). Add running normalisation in your learner if you prefer it.

**Commands** are resampled every 5 s:
- v_x ∈ [−1, 1] m/s;
- ω_z ∈ [−2, 2] rad/s;
- base height (hip-axis height) ∈ [0.117, 0.223] m.

**Terminations:**
- tilt > 1 rad;
- base height < 0.06 m;
- base_link contact force > 1 N;
- the 20 s time-out.

## 8. Connecting your RL policy

```python
from isaac_lab.interfaces import PolicyInterface, POLICY_OBS_DIM, ACTION_DIM
class MyPolicy(PolicyInterface):
    def __init__(self): ...                          # load your network
    def act(self, obs):                              # obs: [num_envs, 31] torch tensor
        return my_net(obs).clamp(-1, 1)              # -> [num_envs, 8]
```

Run it:

```bash
./isaaclab.sh -p <WB8>/scripts/run_env.py --policy my_module:MyPolicy --num_envs 4096
```

For training, use the gym id `WB8-Direct-v0` with your own learner. Subclass `WB8Env` and implement `_get_rewards`. Other changes go through `WB8EnvCfg`:
- the action scales;
- `wheel_control_mode`;
- the reset noise;
- the observation terms.

`interfaces.py` has no Isaac dependency, so the same `PolicyInterface` runs on the Raspberry Pi 5 with observations built from Teensy telemetry.

**Porting to Isaac Lab 3.1 / Isaac Sim 6.3:**
- rename the imports `isaaclab_physx` → `isaaclab_isaacsim`;
- keep the actuator field names already used here (`actuator_effort_limit`, `joint_effort_limit`). They are the 3.0 names that survive in 3.1.

## 9. Domain randomisation (recommended, not implemented)

Centre the ranges on the values in `robot_params.py`:
- link masses ±10 % and COM ±5 mm;
- leg PD gains ±20 %;
- joint friction and armature ±50 %;
- tyre friction 0.6–1.2;
- IMU noise (gyro 0.01 rad/s, accelerometer 0.05 m/s²);
- action latency 0–10 ms;
- push forces up to 10 N for 0.1 s.

Use Isaac Lab's `EventTermCfg` or your own reset hook.
