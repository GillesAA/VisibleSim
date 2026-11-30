import argparse
import os

import gymnasium as gym
import numpy as np
from sb3_contrib import MaskablePPO

from server_env import SimulatorEnv


def resolve_model_path(model_path):
    script_dir = os.path.dirname(os.path.abspath(__file__))
    candidates = [
        model_path,
        f"{model_path}.zip",
        os.path.join(script_dir, model_path),
        os.path.join(script_dir, f"{model_path}.zip"),
    ]

    for candidate in candidates:
        if os.path.exists(candidate):
            return candidate

    raise FileNotFoundError(
        "Model file not found. Checked: " + ", ".join(candidates)
    )


def evaluate_model(
    model_path,
    episodes=10,
    deterministic=True,
    max_episode_steps=20,
    host="127.0.0.1",
    port=5000,
    env_verbose=False,
):
    model_path = resolve_model_path(model_path)

    base_env = SimulatorEnv(host=host, port=port, verbose=env_verbose)
    if max_episode_steps and max_episode_steps > 0:
        env = gym.wrappers.TimeLimit(base_env, max_episode_steps=max_episode_steps)
    else:
        env = base_env

    try:
        model = MaskablePPO.load(model_path, env=env)
        print(f"Loaded model: {model_path}")
        print(
            f"Starting evaluation: episodes={episodes}, deterministic={deterministic}, "
            f"max_episode_steps={max_episode_steps if max_episode_steps > 0 else 'disabled'}"
        )

        episode_rewards = []
        episode_lengths = []
        success_count = 0
        trunc_count = 0

        for ep in range(1, episodes + 1):
            obs, _ = env.reset()
            ep_reward = 0.0
            ep_len = 0
            terminated = False
            truncated = False

            while not (terminated or truncated):
                action_mask = np.asarray(obs.get("action_mask", []), dtype=np.float32)
                if action_mask.size == 0 or float(np.sum(action_mask)) <= 0.0:
                    print(f"Episode {ep}: no valid actions in mask, stopping episode early")
                    truncated = True
                    break

                action, _ = model.predict(
                    obs,
                    deterministic=deterministic,
                    action_masks=action_mask,
                )
                obs, reward, terminated, truncated, _ = env.step(int(action))
                ep_reward += float(reward)
                ep_len += 1

            success = bool(terminated)
            success_count += int(success)
            trunc_count += int(truncated and not terminated)
            episode_rewards.append(ep_reward)
            episode_lengths.append(ep_len)

            print(
                f"Episode {ep}: reward={ep_reward:.3f}, length={ep_len}, "
                f"terminated={terminated}, truncated={truncated}"
            )

        rewards_np = np.asarray(episode_rewards, dtype=np.float32)
        lengths_np = np.asarray(episode_lengths, dtype=np.float32)

        print("\n=== Evaluation Summary ===")
        print(f"episodes={episodes}")
        print(f"success_rate={success_count / max(1, episodes):.3f} ({success_count}/{episodes})")
        print(f"truncation_rate={trunc_count / max(1, episodes):.3f} ({trunc_count}/{episodes})")
        print(f"reward_mean={float(np.mean(rewards_np)):.3f}")
        print(f"reward_std={float(np.std(rewards_np)):.3f}")
        print(f"reward_min={float(np.min(rewards_np)):.3f}")
        print(f"reward_max={float(np.max(rewards_np)):.3f}")
        print(f"length_mean={float(np.mean(lengths_np)):.2f}")
        print(f"length_std={float(np.std(lengths_np)):.2f}")

    finally:
        env.close()


def parse_args():
    parser = argparse.ArgumentParser(description="Evaluate MaskablePPO on autotest_v2 socket env")
    parser.add_argument(
        "--model",
        type=str,
        default="ppo_autotest_v2_agent",
        help="Path to model (.zip optional).",
    )
    parser.add_argument("--episodes", type=int, default=10)
    parser.add_argument(
        "--deterministic",
        action="store_true",
        help="Use deterministic actions (default: stochastic).",
    )
    parser.add_argument(
        "--max-episode-steps",
        type=int,
        default=20,
        help="Truncate episodes after this many steps (set 0 to disable).",
    )
    parser.add_argument("--host", type=str, default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--env-verbose", action="store_true")
    return parser.parse_args()


if __name__ == "__main__":
    args = parse_args()
    evaluate_model(
        model_path=args.model,
        episodes=args.episodes,
        deterministic=args.deterministic,
        max_episode_steps=args.max_episode_steps,
        host=args.host,
        port=args.port,
        env_verbose=args.env_verbose,
    )
