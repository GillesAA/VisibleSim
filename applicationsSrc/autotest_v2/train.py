import argparse
import os

import gymnasium as gym
import numpy as np
from sb3_contrib import MaskablePPO
from sb3_contrib.common.wrappers import ActionMasker
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.callbacks import CallbackList
from stable_baselines3.common.callbacks import CheckpointCallback
from stable_baselines3.common.monitor import Monitor

from server_env import SimulatorEnv


class SocketMaskWrapper(gym.Wrapper):
    """Track the latest observation so ActionMasker can query the current mask."""

    def __init__(self, env):
        super().__init__(env)
        self._last_obs = None

    def reset(self, **kwargs):
        obs, info = self.env.reset(**kwargs)
        self._last_obs = obs
        return obs, info

    def step(self, action):
        obs, reward, terminated, truncated, info = self.env.step(action)
        self._last_obs = obs
        return obs, reward, terminated, truncated, info

    def get_action_mask(self):
        if self._last_obs is None:
            return np.ones(self.action_space.n, dtype=np.float32)

        mask = np.asarray(self._last_obs.get("action_mask", []), dtype=np.float32)
        if mask.size == self.action_space.n:
            return mask

        # Keep mask size aligned with action space if upstream message shape drifts.
        fixed = np.zeros(self.action_space.n, dtype=np.float32)
        copy_n = min(mask.size, self.action_space.n)
        if copy_n > 0:
            fixed[:copy_n] = mask[:copy_n]
        return fixed


def mask_fn(env):
    return env.get_action_mask()


class EpisodeSummaryCallback(BaseCallback):
    """Print exactly one summary line per finished episode."""

    def __init__(self):
        super().__init__()
        self.episode_count = 0

    def _on_step(self) -> bool:
        infos = self.locals.get("infos", [])
        dones = self.locals.get("dones", [])

        for done, info in zip(dones, infos):
            if not done:
                continue
            ep = info.get("episode")
            if ep is None:
                continue

            self.episode_count += 1
            truncated = bool(info.get("TimeLimit.truncated", False))
            print(
                f"Episode {self.episode_count}: reward={ep['r']:.3f}, "
                f"length={int(ep['l'])}, truncated={truncated}"
            )
        return True


class PeriodicStatsCallback(BaseCallback):
    """Print compact model/training stats every N timesteps."""

    def __init__(self, every_steps=5000):
        super().__init__()
        self.every_steps = max(1, int(every_steps))
        self._last_print = 0

    def _on_step(self) -> bool:
        t = int(self.num_timesteps)
        if t - self._last_print < self.every_steps:
            return True
        self._last_print = t

        ep_infos = list(self.model.ep_info_buffer) if self.model.ep_info_buffer is not None else []
        if ep_infos:
            mean_r = float(np.mean([e["r"] for e in ep_infos]))
            mean_l = float(np.mean([e["l"] for e in ep_infos]))
        else:
            mean_r = float("nan")
            mean_l = float("nan")

        lr = self.model.policy.optimizer.param_groups[0]["lr"]
        progress = float(self.model._current_progress_remaining)
        print(
            f"[stats] t={t} progress={progress:.3f} "
            f"lr={lr:.2e} ep_mean_reward={mean_r:.3f} ep_mean_len={mean_l:.1f}"
        )
        return True


def build_model(env, load_model_path=None):
    # Hyperparameters inspired by rl_agentv3.py
    model = MaskablePPO(
        "MultiInputPolicy",
        env,
        learning_rate=1e-4,
        ent_coef=0.1,
        vf_coef=0.25,
        n_steps=2048,
        batch_size=64,
        n_epochs=10,
        verbose=1,
    )

    if load_model_path:
        old_model = MaskablePPO.load(load_model_path, env=env)
        model.policy.load_state_dict(old_model.policy.state_dict())
        print(f"Loaded weights from: {load_model_path}")

    return model


def train_ppo_agent(
    total_timesteps=200_000,
    load_model_path="./ppo_autotest_v2_agent.zip",
    save_model_path="ppo_autotest_v2_agentfinetuned",
    checkpoint_dir="./checkpoints",
    checkpoint_freq=10_000,
    log_dir="./logs",
    max_episode_steps=10,
    stats_every_steps=5_000,
):
    # Create directories relative to script location
    script_dir = os.path.dirname(os.path.abspath(__file__))
    log_dir = os.path.join(script_dir, log_dir) if not os.path.isabs(log_dir) else log_dir
    checkpoint_dir = os.path.join(script_dir, checkpoint_dir) if not os.path.isabs(checkpoint_dir) else checkpoint_dir
    
    os.makedirs(log_dir, exist_ok=True)
    os.makedirs(checkpoint_dir, exist_ok=True)

    base_env = SimulatorEnv(verbose=False)
    if max_episode_steps and max_episode_steps > 0:
        base_env = gym.wrappers.TimeLimit(base_env, max_episode_steps=max_episode_steps)
    wrapped_env = SocketMaskWrapper(base_env)
    wrapped_env = ActionMasker(wrapped_env, mask_fn)
    wrapped_env = Monitor(wrapped_env, log_dir)

    model = build_model(wrapped_env, load_model_path=load_model_path)

    checkpoint_callback = CheckpointCallback(
        save_freq=checkpoint_freq,
        save_path=checkpoint_dir,
        name_prefix="ppo_autotest_v2",
    )

    episode_callback = EpisodeSummaryCallback()
    callback_list = [checkpoint_callback, episode_callback]
    if stats_every_steps and stats_every_steps > 0:
        callback_list.append(PeriodicStatsCallback(every_steps=stats_every_steps))
    callbacks = CallbackList(callback_list)

    model.learn(total_timesteps=total_timesteps, callback=callbacks)
    model.save(save_model_path)
    print(f"Saved trained model to: {save_model_path}")

    rewards = wrapped_env.get_episode_rewards()
    lengths = wrapped_env.get_episode_lengths()
    print("Logged episode rewards:", rewards)
    print("Logged episode lengths:", lengths)

    wrapped_env.close()


def parse_args():
    parser = argparse.ArgumentParser(description="Train MaskablePPO on autotest_v2 socket env")
    parser.add_argument("--timesteps", type=int, default=200_000)
    parser.add_argument("--load-model", type=str, default=None)
    parser.add_argument("--save-model", type=str, default="ppo_autotest_v2_agent")
    parser.add_argument("--checkpoint-dir", type=str, default="./checkpoints")
    parser.add_argument("--checkpoint-freq", type=int, default=10_000)
    parser.add_argument("--log-dir", type=str, default="./logs")
    parser.add_argument(
        "--max-episode-steps",
        type=int,
        default=10,
        help="Truncate episodes after this many steps (set 0 to disable).",
    )
    parser.add_argument(
        "--stats-every-steps",
        type=int,
        default=5_000,
        help="Print model/training stats every N timesteps (set 0 to disable).",
    )
    return parser.parse_args()


if __name__ == "__main__":
    args = parse_args()
    train_ppo_agent(
        total_timesteps=args.timesteps,
        load_model_path=args.load_model,
        save_model_path=args.save_model,
        checkpoint_dir=args.checkpoint_dir,
        checkpoint_freq=args.checkpoint_freq,
        log_dir=args.log_dir,
        max_episode_steps=args.max_episode_steps,
        stats_every_steps=args.stats_every_steps,
    )
