import random, os
import numpy as np
from sb3_contrib import MaskablePPO
from sb3_contrib.common.wrappers import ActionMasker
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.callbacks import CheckpointCallback
from SimEnv import SimulatorEnv


class RandomAgent:
    """Baseline agent that picks random actions from the action space."""
    def __init__(self, action_space, mask):
        self.action_space = action_space
        self.mask = mask

    def select_action(self, state=None):
        # expect state to be a dict with "mask" or just a mask array
        mask = np.asarray(self.mask, dtype=bool)
        valid_indices = np.nonzero(mask)[0]
        if valid_indices.size == 0:
            # fallback: choose a default index (e.g., 0) or raise
            return 0
        return int(random.choice(valid_indices))
    
    def action_space_change(self, new_action_space):
        """Update the action space if it changes."""
        self.action_space = new_action_space

    def mask_change(self, new_mask):
        """Update the mask if it changes."""
        self.mask = new_mask


def run_random_agent():
    """Run a few episodes with the RandomAgent to test the environment loop."""
    env = SimulatorEnv(
        config_path="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/config.xml",
        sim_command="./autotest -R -t",
        output_dir="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/",
        graph_path="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/graph_edges.txt",
        orig_config_path="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/orig.xml"
    )

    # reset environment and get initial action space
    observation = env.reset()
    mask = observation["mask"] if isinstance(observation, dict) and "mask" in observation else observation
    action_space = observation["coords"] if isinstance(observation, dict) and "coords" in observation else observation
    agent = RandomAgent(action_space, mask)

    episodes = 1  # how many episodes to run
    steps_per_episode = 10  # max steps in each episode

    for ep in range(episodes):
        print(f"\n=== Episode {ep+1} ===")
        total_reward = 0

        for step in range(steps_per_episode):
            if not env.possible_coords:
                print(" No possible coords yet, skipping step.")
                break
            agent.action_space_change(action_space)
            agent.mask_change(mask)
            action = agent.select_action()
            print(f" Selected action from mask: {mask}")
            observation, reward, terminated, truncated, info = env.step(action)
            action_space = observation["coords"] if isinstance(observation, dict) and "coords" in observation else observation
            mask = observation["mask"] if isinstance(observation, dict) and "mask" in observation else observation
            total_reward += reward

            print(f" Step {step}: Action={action}, Reward={reward}, Coords={action_space}")

        print(f" Episode {ep+1} finished with total reward {total_reward}")
        env.reset()

def mask_fn(env):
    return env.get_action_mask()

def train_ppo_agent():
    """Train a PPO agent in the environment."""
    env = SimulatorEnv(
        config_path="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/config.xml",
        sim_command="./autotest -R -t",
        output_dir="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/",
        graph_path="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/graph_edges.txt",
        orig_config_path="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/orig.xml"
    )

    log_dir = "./logs/"
    os.makedirs(log_dir, exist_ok=True)

    # Wrap with ActionMasker so MaskablePPO can use masks
    env = ActionMasker(env, mask_fn)
    env = Monitor(env, log_dir)  # Monitor to log episode rewards and lengths

    # model = MaskablePPO("MultiInputPolicy", env, verbose=1)
    # Load the model trained up to 100k timesteps
    model = MaskablePPO.load("./checkpoints/ppo_pathfinder_30000_steps300k", env=env)

    # Save checkpoints every 10k steps
    checkpoint_callback = CheckpointCallback(
        save_freq=10_000,
        save_path="./checkpoints/",
        name_prefix="ppo_pathfinder"
    )

    model.learn(total_timesteps=100000, callback=checkpoint_callback)
    model.save("ppo_autotest_agent")

    rewards = env.get_episode_rewards()
    lengths = env.get_episode_lengths()
    print("Logged episode rewards:", rewards)
    print("Logged episode lengths:", lengths)
    # To load the model later:
    # model = PPO.load("ppo_autotest_agent")

if __name__ == "__main__":
    train_ppo_agent()
    
