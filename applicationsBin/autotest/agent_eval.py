from sb3_contrib import MaskablePPO
from sb3_contrib.common.wrappers import ActionMasker
from stable_baselines3.common.monitor import Monitor
from gymnasium.wrappers import TimeLimit
from SimEnv import SimulatorEnv
import numpy as np

def mask_fn(env):
    return env.get_action_mask()

def make_eval_env(max_steps=35):
    env = SimulatorEnv(
        config_path="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/config.xml",
        sim_command="./autotest -R -t",
        output_dir="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/",
        graph_path="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/graph_edges.txt",
        orig_config_path="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/orig.xml"
    )
    env = ActionMasker(env, mask_fn)
    env = Monitor(env, "./eval_logs")
    return env

def evaluate_model(model_path, n_episodes=1000, max_steps=40):
    env = make_eval_env(max_steps)
    model = MaskablePPO.load(model_path, env=env)
    succ = 0
    rewards = []
    lengths = []
    for _ in range(n_episodes):
        obs, _ = env.reset()
        done = False
        total_r = 0.0
        steps = 0
        while not done:
            mask = obs["mask"]
            a, _ = model.predict(obs, action_masks=mask, deterministic=True)
            # print(obs, a)  # Debug: print observation and action
            # print(mask_fn)  # Debug: print action mask
            obs, r, terminated, truncated, info = env.step(int(a))
            total_r += float(r)
            steps += 1
            done = bool(terminated or truncated)
        rewards.append(total_r); lengths.append(steps)
        if terminated:
            succ += 1
    env.close()
    return {"success_rate": succ/n_episodes, "avg_reward": np.mean(rewards), "avg_length": np.mean(lengths)}

# usage
print(evaluate_model("./ppo_autotest_agent900+400(mmg_klreg)", n_episodes=500))
