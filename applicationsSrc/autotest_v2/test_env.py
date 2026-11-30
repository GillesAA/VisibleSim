from server_env import SimulatorEnv
import numpy as np
import socket

MAX_EPISODE_STEPS = 20
MAX_EPISODES = 100
RESET_TIMEOUT_SEC = 5.0


def extract_goals_from_obs(obs, max_coords, max_goals):
    """Extract goal coordinates from observation."""
    coords = np.asarray(obs["coords"], dtype=np.float32)
    start = max_coords * 3
    goals_flat = coords[start:start + (max_goals * 3)]

    goals = []
    for i in range(max_goals):
        triplet = goals_flat[i * 3:(i + 1) * 3]
        goal = tuple(int(v) for v in triplet.tolist())
        if goal != (0, 0, 0):
            goals.append(goal)
    return goals


def distance_3d(a, b):
    """Euclidean distance between two 3D coordinates."""
    return np.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def choose_action(obs, env, current_goals, visited_coords):
    """
    Smart action selection:
    1. If any goal is visible in valid actions, choose it (prioritize),
    2. Otherwise, randomly choose from actions closer to the nearest goal,
    3. Otherwise, random valid action.
    """
    valid_actions = np.where(obs["action_mask"] == 1.0)[0]
    if len(valid_actions) == 0:
        return None

    fresh_actions = [
        int(action_idx)
        for action_idx in valid_actions
        if tuple(env.current_candidates[action_idx]) not in visited_coords
    ]

    # Check if goals are in valid actions. Revisit is allowed here for fairness.
    if current_goals:
        for goal in current_goals:
            for action_idx in valid_actions:
                if tuple(env.current_candidates[action_idx]) == goal:
                    return int(action_idx)

    # If goals exist, choose random from actions closer than current distance to goal
    if current_goals:
        agent_pos = np.array([0, 0, 0])  # Assume agent is at origin in motion list
        nearest_goal = min(current_goals, key=lambda g: distance_3d(agent_pos, g))

        closer_actions = []
        goal_dist = distance_3d(agent_pos, nearest_goal)

        for action_idx in valid_actions:
            action_coord = tuple(env.current_candidates[action_idx])
            if distance_3d(action_coord, nearest_goal) < goal_dist:
                closer_actions.append(int(action_idx))

        if closer_actions:
            closer_fresh_actions = [
                a for a in closer_actions
                if tuple(env.current_candidates[a]) not in visited_coords
            ]
            if closer_fresh_actions:
                return int(np.random.choice(closer_fresh_actions))
            return int(np.random.choice(closer_actions))

    # Fallback: prefer unvisited random action, else allow revisit.
    if fresh_actions:
        return int(np.random.choice(fresh_actions))
    return int(np.random.choice(valid_actions))

if __name__ == "__main__":
    print(f"Starting random agent evaluation: episodes={MAX_EPISODES}, max_steps={MAX_EPISODE_STEPS}")
    env = SimulatorEnv(verbose=False)

    episode_rewards = []
    episode_lengths = []
    success_count = 0
    trunc_count = 0

    for ep_num in range(1, MAX_EPISODES + 1):
        # Reset and get initial observation
        try:
            obs, _ = env.reset()
        except Exception as e:
            print(f"Episode {ep_num}: Reset failed: {type(e).__name__}: {e}")
            break

        ep_reward = 0.0
        ep_len = 0
        terminated = False
        truncated = False
        visited_coords = set()

        for step in range(MAX_EPISODE_STEPS):
            current_goals = extract_goals_from_obs(obs, env.max_coords, env.max_goals)
            action = choose_action(obs, env, current_goals, visited_coords)

            if action is None:
                print(f"Episode {ep_num}: No valid actions available")
                truncated = True
                break

            chosen_coord = tuple(env.current_candidates[action])
            visited_coords.add(chosen_coord)

            try:
                obs, reward, terminated, truncated, _ = env.step(action)
                ep_reward += float(reward)
                ep_len += 1

                if terminated or truncated:
                    break

            except Exception as e:
                print(f"Episode {ep_num}, Step {step + 1}: Step failed: {type(e).__name__}: {e}")
                truncated = True
                break

        success = bool(terminated)
        success_count += int(success)
        trunc_count += int(truncated and not terminated)
        episode_rewards.append(ep_reward)
        episode_lengths.append(ep_len)

        print(
            f"Episode {ep_num}: reward={ep_reward:.3f}, length={ep_len}, "
            f"terminated={terminated}, truncated={truncated}"
        )
        if terminated:
            print(f"Episode {ep_num}: visited_coords={len(visited_coords)}")

    rewards_np = np.asarray(episode_rewards, dtype=np.float32)
    lengths_np = np.asarray(episode_lengths, dtype=np.float32)

    print("\n=== Random Agent Evaluation Summary ===")
    print(f"episodes={len(episode_rewards)}")
    print(f"success_rate={success_count / max(1, len(episode_rewards)):.3f} ({success_count}/{len(episode_rewards)})")
    print(f"truncation_rate={trunc_count / max(1, len(episode_rewards)):.3f} ({trunc_count}/{len(episode_rewards)})")
    print(f"reward_mean={float(np.mean(rewards_np)):.3f}")
    print(f"reward_std={float(np.std(rewards_np)):.3f}")
    print(f"reward_min={float(np.min(rewards_np)):.3f}")
    print(f"reward_max={float(np.max(rewards_np)):.3f}")
    print(f"length_mean={float(np.mean(lengths_np)):.2f}")
    print(f"length_std={float(np.std(lengths_np)):.2f}")

    env.close()
    print("Evaluation complete.")
