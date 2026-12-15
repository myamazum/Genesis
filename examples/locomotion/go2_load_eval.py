"""Replay a Go2 policy and record actuator loads at every physics step."""

import argparse
import hashlib
import json
import math
import pickle
from importlib import metadata
from pathlib import Path

from actuator_telemetry import LoadRecorder, MotorModel


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("-e", "--exp-name", default="go2-walking", help="Experiment directory under logs/")
    parser.add_argument("--ckpt", type=int, default=100, help="Checkpoint iteration")
    parser.add_argument("-t", "--seconds", type=float, default=10.0, help="Requested simulation duration in seconds")
    parser.add_argument("--physics-steps", type=int, default=20, help="Physics steps per 20 ms policy update")
    parser.add_argument(
        "--command", type=float, nargs=3, required=True, metavar=("VX", "VY", "YAW"),
        help="Body velocity command in m/s, m/s and rad/s",
    )
    parser.add_argument("-o", "--output-dir", "--out", type=Path, required=True, help="New output directory")
    parser.add_argument("--motor-models", type=Path, help="JSON map from joint name to MotorModel parameters")
    parser.add_argument("--contact-threshold", type=float, default=5.0, help="Vertical contact force threshold in N")
    parser.add_argument("--impact-window", type=float, default=0.020, help="Measurement window from touchdown in s")
    parser.add_argument("-g", "--gpu", action="store_true", help="Run the simulation on the GPU")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds < 0.02 or args.physics_steps < 1:
        parser.error("seconds must be >= 0.02 and physics-steps >= 1")
    if not all(math.isfinite(x) for x in args.command):
        parser.error("command must be finite")
    if not all(math.isfinite(x) and x > 0 for x in (args.contact_threshold, args.impact_window)):
        parser.error("contact-threshold and impact-window must be positive and finite")
    if args.output_dir.exists():
        parser.error("output directory already exists")

    if int(metadata.version("rsl-rl-lib").split(".")[0]) < 5:
        raise RuntimeError("rsl-rl-lib>=5.0.0 required")
    import torch
    from rsl_rl.runners import OnPolicyRunner

    import genesis as gs
    from go2_env import Go2Env

    models = {}
    if args.motor_models is not None:
        params = json.loads(args.motor_models.read_text(encoding="utf-8"))
        models = {name: MotorModel(**values) for name, values in params.items()}

    log_dir = Path("logs") / args.exp_name
    checkpoint = log_dir / f"model_{args.ckpt}.pt"
    cfg_path = log_dir / "cfgs.pkl"
    # Load configuration and weights from a trusted local training run.
    with cfg_path.open("rb") as handle:
        env_cfg, obs_cfg, reward_cfg, command_cfg, train_cfg = pickle.load(handle)
    reward_cfg["reward_scales"] = {}
    # Fix both bounds so resets and periodic command sampling use the same command.
    for key, value in zip(("lin_vel_x_range", "lin_vel_y_range", "ang_vel_range"), args.command):
        command_cfg[key] = [value, value]

    gs.init(backend=gs.gpu if args.gpu else gs.cpu)
    env = Go2Env(
        num_envs=1,
        env_cfg=env_cfg,
        obs_cfg=obs_cfg,
        reward_cfg=reward_cfg,
        command_cfg=command_cfg,
        show_viewer=False,
        physics_steps_per_control=args.physics_steps,
        preserve_foot_links=True,
    )
    runner = OnPolicyRunner(env, train_cfg, str(log_dir), device=gs.device)
    runner.load(str(checkpoint))
    policy = runner.get_inference_policy(device=gs.device)
    obs = env.reset()
    recorder = LoadRecorder(
        args.output_dir,
        env.robot,
        env_cfg["joint_names"],
        env.FOOT_NAMES,
        env.dt / args.physics_steps,
        models=models,
        contact_threshold_N=args.contact_threshold,
        impact_window_s=args.impact_window,
        metadata={
            "checkpoint": str(checkpoint),
            "checkpoint_sha256": sha256(checkpoint),
            "cfg_sha256": sha256(cfg_path),
            "command_body_xy_yaw": args.command,
            "policy_dt_s": env.dt,
            "physics_steps_per_control": args.physics_steps,
            "backend": "gpu" if args.gpu else "cpu",
            "requested_duration_s": args.seconds,
            "preserve_foot_links": True,
        },
    )
    env.load_recorder = recorder
    reason = "error_or_interrupted"
    try:
        with torch.no_grad():
            for _ in range(math.floor(args.seconds / env.dt + 1e-9)):
                obs, _, dones, infos = env.step(policy(obs))
                if bool(dones.any()):
                    reason = "timeout" if bool(infos["time_outs"].any()) else "terminated"
                    break
            else:
                reason = "completed"
    finally:
        env.load_recorder = None
        recorder.close(reason=reason)
    print(f"{reason}: {recorder.steps} samples, {recorder.steps * recorder.dt:.3f} s; {args.output_dir}")


if __name__ == "__main__":
    main()
