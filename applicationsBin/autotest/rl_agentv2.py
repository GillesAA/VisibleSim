import os
# Maskable PPO + action masking wrapper
from sb3_contrib import MaskablePPO
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.callbacks import CheckpointCallback
from sb3_contrib.common.wrappers import ActionMasker  # <-- correct wrapper import

# (optional) monitoring
from stable_baselines3.common.monitor import Monitor

from SimEnv import SimulatorEnv

def mask_fn(env):
    return env.get_action_mask()

def train_ppo_agent():
    log_dir = "./logs/"
    os.makedirs(log_dir, exist_ok=True)
    # os.makedirs("./checkpoints/", exist_ok=True)
    env = SimulatorEnv(
        config_path="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/config.xml",
        sim_command="./autotest -t",
        output_dir="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/",
        graph_path="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/graph_edges.txt",
        orig_config_path="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/orig.xml"
    )

    env = ActionMasker(env, mask_fn) 
    env = Monitor(env, log_dir)

    # model = MaskablePPO("MultiInputPolicy", env, verbose=1)

    # Load old model
    model = MaskablePPO.load("./ppo_autotest_agent750k(mmg)", env=env)

    # Create a new model with new hyperparameters
    new_model = MaskablePPO("MultiInputPolicy", env,
        learning_rate=1e-4,
        ent_coef=0.1,  # Increase from 0.01 to 0.1 (10x more exploration)
        vf_coef=0.25,   # Increase from 0.25 to help value function learn
        n_steps=2048,
        batch_size=64,
        n_epochs=10,
        verbose=1,
    )

    # Copy weights
    new_model.policy.load_state_dict(model.policy.state_dict())

    # Save checkpoints every 10k steps
    checkpoint_callback = CheckpointCallback(
        save_freq=10000,
        save_path="./checkpoints/",
        name_prefix="ppo_pathfinder"
    )

    # Train
    new_model.learn(
        total_timesteps=100000,
        callback=checkpoint_callback
    )
    new_model.save("ppo_autotest_agent(mmgrr)")

    # Evaluate/log rewards
    rewards = env.get_episode_rewards()
    lengths = env.get_episode_lengths()
    print("Logged episode rewards:", rewards)
    print("Logged episode lengths:", lengths)


if __name__ == "__main__":
    train_ppo_agent()