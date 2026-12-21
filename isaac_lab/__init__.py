"""
WB-8 Isaac Lab 3.0 integration package.

    from isaac_lab.robot_cfg import WB8_CFG            # ArticulationCfg (native USD)
    from isaac_lab.scene_cfg import WB8SceneCfg        # ground + robot + IMU + contacts
    from isaac_lab.environment_cfg import WB8Env, WB8EnvCfg   # DirectRLEnv scaffold
    from isaac_lab import interfaces                   # action/observation contract (no Isaac deps)

Importing this package registers the gym id ``WB8-Direct-v0``. Isaac Lab must already be
importable, and the add-the-repo-root-to-sys.path step comes first. The scripts in
scripts/ do both.
"""
try:
    import gymnasium as gym

    gym.register(
        id="WB8-Direct-v0",
        entry_point=f"{__name__}.environment_cfg:WB8Env",
        disable_env_checker=True,
        kwargs={"env_cfg_entry_point": f"{__name__}.environment_cfg:WB8EnvCfg"},
    )
except Exception:  # gymnasium missing (e.g. on the robot) - interfaces.py still importable
    pass
