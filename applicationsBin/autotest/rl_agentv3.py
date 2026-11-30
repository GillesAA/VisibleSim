import os
import torch
from sb3_contrib import MaskablePPO
from sb3_contrib.ppo_mask.ppo_mask import MaskablePPO as MaskablePPO_Base
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.callbacks import CheckpointCallback
from sb3_contrib.common.wrappers import ActionMasker
from SimEnv import SimulatorEnv

# --------------- Action Mask ----------------
def mask_fn(env):
    return env.get_action_mask()

# --------------- KL-Regularized PPO ----------------
class MaskablePPOWithKL(MaskablePPO_Base):
    def __init__(self, *args, kl_coef=0.05, ref_policy=None, **kwargs):
        super().__init__(*args, **kwargs)
        self.kl_coef = kl_coef
        self.ref_policy = ref_policy  # frozen copy of the old policy

    def train(self):
        """Override PPO train() to add KL regularization."""
        super().train()  # run standard PPO training

        # Compute KL divergence penalty between new and old policies
        if self.ref_policy is not None:
            obs = self.rollout_buffer.observations

            # Handle dict observations (MultiInputPolicy)
            if isinstance(obs, dict):
                obs_tensor = {
                    k: torch.as_tensor(v, device=self.device, dtype=torch.float32)
                    for k, v in obs.items()
                }
            else:
                obs_tensor = torch.as_tensor(obs, device=self.device, dtype=torch.float32)

            # Get the distributions
            with torch.no_grad():
                old_dist = self.ref_policy.get_distribution(obs_tensor)
                old_logits = old_dist.distribution.logits
                old_probs = torch.softmax(old_logits, dim=-1)

            new_dist = self.policy.get_distribution(obs_tensor)
            new_logits = new_dist.distribution.logits
            new_log_probs = torch.log_softmax(new_logits, dim=-1)

            # Manual KL divergence (p * (log p - log q))
            kl_div = (old_probs * (torch.log(old_probs + 1e-8) - new_log_probs)).sum(-1).mean()

            # Add regularization penalty
            loss = self.kl_coef * kl_div
            loss.backward()
            self.policy.optimizer.step()
            self.policy.optimizer.zero_grad()

            print(f"[KL Reg] KL divergence: {kl_div.item():.6f}")

# --------------- Training ----------------
def train_ppo_agent():
    log_dir = "./logs/"
    os.makedirs(log_dir, exist_ok=True)
    os.makedirs("./checkpoints/", exist_ok=True)

    env = SimulatorEnv(
        config_path="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/config.xml",
        sim_command="./autotest -t",
        output_dir="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/",
        graph_path="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/graph_edges.txt",
        orig_config_path="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/orig.xml"
    )

    env = ActionMasker(env, mask_fn)
    env = Monitor(env, log_dir)

    # Load old model (trained on full graph)
    old_model = MaskablePPO.load("./ppo_autotest_agent900+200(mmg_klreg)", env=env)

    # Create new model with same architecture, fine-tuning for robustness
    new_model = MaskablePPOWithKL(
        "MultiInputPolicy",
        env,
        learning_rate=1e-4,
        ent_coef=0.1,
        vf_coef=0.25,
        n_steps=2048,
        batch_size=64,
        n_epochs=10,
        verbose=1,
        kl_coef=0.05,             # KL penalty coefficient
        ref_policy=old_model.policy  # reference to old policy
    )

    # Copy weights
    new_model.policy.load_state_dict(old_model.policy.state_dict())

    # Checkpoints
    checkpoint_callback = CheckpointCallback(
        save_freq=10000,
        save_path="./checkpoints/",
        name_prefix="ppo_pathfinder"
    )

    # Fine-tune with KL regularization
    new_model.learn(total_timesteps=200000, callback=checkpoint_callback)

    new_model.save("ppo_autotest_agent(mmg_klreg)")

    # Log rewards
    rewards = env.get_episode_rewards()
    lengths = env.get_episode_lengths()
    print("Logged episode rewards:", rewards)
    print("Logged episode lengths:", lengths)


if __name__ == "__main__":
    train_ppo_agent()
