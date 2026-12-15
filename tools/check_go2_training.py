"""Run a short PPO training and checkpoint-reload regression using the existing Go2 example.

Run from the root of the Genesis checkout to be tested. The output directory
must not already exist. This is a smoke test, not a walking-performance benchmark.
"""

import argparse
import json
import subprocess
import sys
from importlib import metadata
from pathlib import Path

import numpy as np
import torch

# Resolve the engine and example from the selected checkout, not the editable installation.
repo = Path.cwd()
sys.path.insert(0, str(repo / "examples" / "locomotion"))
sys.path.insert(0, str(repo))

from go2_train import Go2Env, OnPolicyRunner, get_cfgs, get_train_cfg

import genesis as gs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--num-envs", type=int, default=8)
    parser.add_argument("--iterations", type=int, default=2)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--inference-steps", type=int, default=24)
    parser.add_argument(
        "--reference", type=Path, help="Compare with a prior summary.json on the same CPU and dependencies"
    )
    args = parser.parse_args()
    if args.num_envs < 4 or args.iterations < 1 or args.inference_steps < 1:
        parser.error("Require at least 4 environments, 1 training iteration and 1 inference step.")
    if not Path(gs.__file__).resolve().is_relative_to(repo):
        raise RuntimeError("Genesis did not import from the current checkout.")
    args.output.mkdir(parents=True, exist_ok=False)
    torch.set_num_threads(1)
    gs.init(backend=gs.cpu, precision="32", logging_level="warning", seed=args.seed, performance_mode=True)
    env_cfg, obs_cfg, reward_cfg, command_cfg = get_cfgs()
    train_cfg = get_train_cfg("go2-training-regression")
    env = Go2Env(args.num_envs, env_cfg, obs_cfg, reward_cfg, command_cfg)
    runner = OnPolicyRunner(env, train_cfg, str(args.output), device=gs.device)

    # Fix the policy input so the before/after difference tests the policy update, not a new observation.
    obs = env.reset()
    assert obs["policy"].shape == (args.num_envs, 45)
    reference_obs = obs.clone()
    with torch.no_grad():
        initial_actions = runner.get_inference_policy(device=gs.device)(reference_obs).clone()
    runner.learn(num_learning_iterations=args.iterations, init_at_random_ep_len=True)
    checkpoint = args.output / f"model_{runner.current_learning_iteration}.pt"
    if not checkpoint.is_file():
        raise RuntimeError("Training did not write its final checkpoint.")

    runner.load(str(checkpoint))
    policy = runner.get_inference_policy(device=gs.device)
    # RSL-RL's rollout creates inference tensors in the existing environment.
    # Continue inference under the same context when reusing that environment.
    with torch.inference_mode():
        final_actions = policy(reference_obs)
        assert torch.isfinite(final_actions).all()
        policy_change = (final_actions - initial_actions).abs().max().item()
        assert policy_change > 0.0, "Policy did not change on the fixed observation."

        obs = env.reset()
        trace = []
        for _ in range(args.inference_steps):
            actions = policy(obs)
            obs, rewards, dones, _ = env.step(actions)
            assert actions.shape == (args.num_envs, 12)
            assert obs["policy"].shape == (args.num_envs, 45)
            assert rewards.shape == dones.shape == (args.num_envs,)
            assert (
                torch.isfinite(actions).all() and torch.isfinite(obs["policy"]).all() and torch.isfinite(rewards).all()
            )
            trace.append(
                {
                    "actions": actions.tolist(),
                    "observations": obs["policy"].tolist(),
                    "rewards": rewards.tolist(),
                    "dones": dones.tolist(),
                }
            )

    summary = {
        "revision": subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip(),
        "versions": {p: metadata.version(p) for p in ("genesis-world", "torch", "rsl-rl-lib", "tensordict", "mujoco")},
        "config": {
            "backend": "cpu",
            "num_envs": args.num_envs,
            "iterations": args.iterations,
            "seed": args.seed,
            "inference_steps": args.inference_steps,
            "num_steps_per_env": train_cfg["num_steps_per_env"],
            "threads": torch.get_num_threads(),
        },
        "checkpoint": checkpoint.name,
        "max_policy_change": policy_change,
        "trace": trace,
    }
    if args.reference:
        ref = json.loads(args.reference.read_text(encoding="utf-8"))
        if summary["config"] != ref["config"] or summary["versions"] != ref["versions"]:
            raise ValueError("Reference run used different dependencies or experiment settings.")
        np.testing.assert_allclose(summary["max_policy_change"], ref["max_policy_change"], rtol=1e-5, atol=1e-6)
        for key in ("actions", "observations", "rewards"):
            np.testing.assert_allclose(
                [step[key] for step in trace], [step[key] for step in ref["trace"]], rtol=1e-5, atol=1e-6
            )
        np.testing.assert_array_equal([step["dones"] for step in trace], [step["dones"] for step in ref["trace"]])
        summary["reference_revision"] = ref["revision"]
        summary["reference_match"] = True
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"Go2 training and {args.inference_steps}-step checkpoint inference passed: {checkpoint.name}")
    print(f"Policy change on fixed observation: {policy_change:.8g}")
    if args.reference:
        print("Baseline comparison passed (rtol=1e-5, atol=1e-6; dones exact).")


if __name__ == "__main__":
    main()
