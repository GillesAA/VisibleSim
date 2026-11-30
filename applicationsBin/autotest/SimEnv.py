import xml.etree.ElementTree as ET
from pathlib import Path
import random
import subprocess
import shutil
import csv
import os
import numpy as np
from datetime import datetime
import gymnasium as gym
from gymnasium import spaces
from astar_graph import parse_graph_file, astar, choose_random_goal, choose_random_goal_from_file, filter_graph


class SimulatorEnv(gym.Env):
    def __init__(self, config_path, sim_command, output_dir, graph_path, orig_config_path=None):
        super().__init__()
        self.max_coords = 8
        self.config_path = Path(config_path)
        self.sim_command = sim_command
        self.output_dir = Path(output_dir)
        self.graph_path = Path(graph_path)
        self.orig_config_path = Path(orig_config_path) if orig_config_path else None

        self.graph = parse_graph_file(graph_path)
        self.start = np.array((10,6,4), dtype=np.float32)  # Example start coordinate
        self.goal, self.to_remove = self.define_goal_and_filter_list("./goals.csv", "./filter_coords.csv")
        # self.goal = np.array(choose_random_goal_from_file("./goals.csv"), dtype=np.float32)
        # self.goal = np.array(choose_random_goal(self.graph, tuple(self.start)), dtype=np.float32)

        # Preload possible coordinates (discrete action space)
        self.possible_coords = self.read_motion_file()
        self.n_actions = len(self.possible_coords) if self.possible_coords else 1

        # Gym API: action = pick an index from possible_coords
        self.action_space = spaces.Discrete(9)

        self.observation_space = spaces.Dict({
            "coords": spaces.Box(low=-np.inf, high=np.inf, shape=(9*3,), dtype=np.float32),
            "mask": spaces.Box(low=0, high=1, shape=(9,), dtype=np.float32),
        })


        # Backup original config for resets
        self.prev_config = self.config_path.with_suffix(".orig.xml")
        shutil.copy(self.config_path, self.prev_config)

        self.history = []
        # Create CSV file for episode tracking
        self.csv_filename = f'episode_outcomes_{datetime.now().strftime("%Y%m%d_%H%M%S")}.csv'
        self.csv_headers = ['timestamp', 'outcome', 'reward', 'steps', 'goal_x', 'goal_y', 'goal_z', 'episode_num']
        
        # Create CSV file with headers
        with open(self.csv_filename, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(self.csv_headers)

        self.current_step = 0

    # def _load_possible_coords(self):
    #     coords_file = self.output_dir / "motions_1.txt"
    #     coords = set()

    #     if not coords_file.exists():
    #         return []

    #     with open(coords_file, "r") as f:
    #         for line in f:
    #             if "Motion to" in line:
    #                 coord_part = line.split("(")[1].split(")")[0]
    #                 coords.add(tuple(map(int, coord_part.split(","))))
    #     return sorted(coords)

    def update_block_position(self, index, new_position):
        """Update a specific block's position in XML."""
        if not isinstance(new_position, (tuple, list)) or len(new_position) != 3:
            raise ValueError("new_position must be a tuple/list of length 3")

        tree = ET.parse(self.config_path)
        root = tree.getroot()

        block_list = root.find(".//blockList")
        blocks = block_list.findall("block")

        if index >= len(blocks):
            raise IndexError("Block index out of range")

        blocks[index].set("position", f"{new_position[0]},{new_position[1]},{new_position[2]}")
        tree.write(self.config_path, encoding="utf-8", xml_declaration=True)

    def run_simulator(self):
        subprocess.run(
            self.sim_command,
            shell=True,
            check=False,# Ignore errors for now
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL
        )

    # def read_motion_file(self, module_index=1):
    #     """Reads motions_X.txt and returns unique visited coordinates."""
    #     motion_file = self.output_dir / f"motions_{module_index}.txt"
    #     coords = set()
    #     with open(motion_file, "r") as f:
    #         for line in f:
    #             if "Motion to" in line:
    #                 coord_part = line.split("(")[1].split(")")[0]
    #                 coords.add(tuple(map(int, coord_part.split(","))))
    #     return list(coords)

    def define_goal_and_filter_list(self, goals_path, filter_path, remove_fraction=0.1, min_remove=1):
        """Choose a random goal and filter coordinates from filter_coords.csv."""
        goal = choose_random_goal_from_file(goals_path)
        goal = np.array(goal, dtype=np.float32)

        filter_path = Path(filter_path)
        candidates = []
        with open(filter_path, "r") as f:
            lines = [
                line for line in f
                if not line.strip().startswith("#") and line.strip()
            ]
        reader = csv.DictReader(lines)

        for row in reader:
            goal_key = tuple(map(float, (row["goal_x"], row["goal_y"], row["goal_z"])))
            if np.allclose(goal_key, tuple(goal)):
                x, y, z = int(row["x"]), int(row["y"]), int(row["z"])
                candidates.append((x, y, z))

        to_remove = set()
        if candidates:
            num_to_remove = max(min_remove, int(len(candidates) * remove_fraction))
            chosen = random.sample(candidates, min(num_to_remove, len(candidates)))
            to_remove = set(chosen)
        # print(f"Filtering out {to_remove}")

        return goal, to_remove

    def read_motion_file(self, module_index=1):
        """
        Reads motions_X.txt and removes preselected coordinates (self.to_remove)
        that were defined when the goal was chosen.
        """
        motion_file = self.output_dir / f"motions_{module_index}.txt"
        coords = set()

        with open(motion_file, "r") as f:
            for line in f:
                if "Motion to" in line:
                    coord_part = line.split("(")[1].split(")")[0]
                    coords.add(tuple(map(int, coord_part.split(","))))

        if hasattr(self, "to_remove") and self.to_remove:
            coords.difference_update(self.to_remove)

        return list(coords)
    
    # def compute_reward(self, chosen_coord):
    #     path, dist = astar(tuple(chosen_coord), tuple(self.goal), self.graph)
    #     if path is None:
    #         return -10.0  # penalty for choosing a dead end
        
    #     if not hasattr(self, "best_dist") or self.best_dist is None:
    #         self.best_dist = dist
    #         self.visited_positions = set([tuple(chosen_coord)]) 
    #         if tuple(chosen_coord) == tuple(self.goal):
    #             return 150.0
    #         return 0.0
        
    #     reward = 0.0
        
    #     if tuple(chosen_coord) == tuple(self.goal):
    #         reward += 150.0
    #         return reward
        
    #     if dist < self.best_dist:
    #         reward += (self.best_dist - dist) * 2.0 
    #         self.best_dist = dist
    #     else:
    #         reward -= 1.0  
        
    #     # Anti-revisiting penalty (prevents loops)
    #     if tuple(chosen_coord) in self.visited_positions:
    #         reward -= 2.0 
    #     else:
    #         self.visited_positions.add(tuple(chosen_coord))
        
    #     reward -= 0.1
        
    #     return reward

    def compute_reward(self, chosen_coord):

        filtered_graph = filter_graph(self.graph, self.to_remove)
        path, dist = astar(tuple(chosen_coord), tuple(self.goal), filtered_graph)

        if path is None:
            return 70.0  # penalty for choosing a dead end
            print("No path found to goal from", chosen_coord)   

        if not hasattr(self, "prev_dist") or self.prev_dist is None:
            self.prev_dist = dist
            self.visited_positions = set([tuple(chosen_coord)])
            return 0.0  # no shaping reward on the first step
        
        reward = (self.prev_dist - dist) - 0.1
        self.prev_dist = dist

        if chosen_coord == tuple(self.goal):
            reward += 150.0

        if tuple(chosen_coord) in self.visited_positions:
            reward -= 0.5  # penalty for revisiting
        else:
            self.visited_positions.add(tuple(chosen_coord))

        return reward

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)

        # Restore config
        if self.orig_config_path is not None:
            with open(self.orig_config_path, 'r', encoding='utf-8') as source_file:
                content = source_file.read()
            with open(self.config_path, 'w', encoding='utf-8') as target_file:
                target_file.write(content)

        # Reset simulator output
        motions_file = self.output_dir / "motions_1.txt"
        if motions_file.exists():
            os.remove(motions_file)

        self.history.clear()
        self.current_step = 0
        self.run_simulator()

        # ok = self.run_simulator()

        # if not ok:# Simulator failed to run
        #     print("Simulator failed to run during reset.")
        #     obs = np.zeros(((self.max_coords+1)*3,), dtype=np.float32)
        #     mask = np.zeros((self.max_coords+1,), dtype=np.float32)
        #     observation = {"coords": obs, "mask": mask}
        #     info = {}
        #     return observation, info
        
        self.goal, self.to_remove = self.define_goal_and_filter_list("./goals.csv", "./filter_coords.csv")
        # self.goal = np.array(choose_random_goal_from_file("./goals.csv"), dtype=np.float32)
        # self.goal = np.array(choose_random_goal(self.graph, tuple(self.start)), dtype=np.float32)
        print(f"!!Coord to skip: {self.to_remove}")
        print(f">>New goal set to: {self.goal}")
        self.best_dist = None
        self.visited_positions = set() 

        # Reload coords
        self.possible_coords = self.read_motion_file()
        self.n_actions = len(self.possible_coords)
        self.action_space = spaces.Discrete(9)

        coords = self.read_motion_file(module_index=1)

        obs, mask = self._coords_to_obs(coords, self.goal)
        observation = {"coords": obs, "mask": mask}
        info = {}

        return observation, info

    def step(self, action):
            # Make sure action is an int
        if isinstance(action, (np.ndarray, list)):
            action = int(action[0])
        else:
            action = int(action)
        if not self.possible_coords:
            raise RuntimeError("No possible coordinates loaded yet — run simulator first to generate them.")
        if action < 0 or action >= len(self.possible_coords):
            raise ValueError(f"Action {action} out of bounds for possible_coords of length {len(self.possible_coords)}")
        
        coord = self.possible_coords[action]
        print(f"Moving to: {coord}")
        self.update_block_position(index=0, new_position=coord)
        reward = self.compute_reward(coord)
        self.run_simulator()

        # ok = self.run_simulator()
        # if not ok:# Simulator failed to run
        #     print("Simulator failed to run during reset.")
        #     obs = np.zeros(((self.max_coords+1)*3,), dtype=np.float32)
        #     mask = np.zeros((self.max_coords+1,), dtype=np.float32)
        #     observation = {"coords": obs, "mask": mask}
        #     info = {"error": "Simulator failed to run"}
        #     reward = -10.0
        #     terminated = True
        #     truncated = False
        #     return observation, reward, terminated, truncated, info

        # Reload coords after running
        self.possible_coords = self.read_motion_file()

        coords = self.read_motion_file(module_index=1)

        obs, mask = self._coords_to_obs(coords, self.goal)
        observation = {"coords": obs, "mask": mask}

        self.history.append({
            "step": self.current_step,
            "action": action,
            "reward": reward,
            "coords": coords
        })
        self.current_step += 1

        terminated = reward == 70
        terminated = coord == tuple(self.goal)
        truncated = self.current_step >= 30

        if terminated:
            print("$ Goal reached! Final Reward:", reward)
        if truncated:
            print("Max steps reached, truncating. Final Reward:", reward)

        if terminated or truncated:
            outcome = "GOAL_REACHED" if terminated else "TRUNCATED"
            
            # Write to CSV
            with open(self.csv_filename, 'a', newline='') as f:
                writer = csv.writer(f)
                writer.writerow([
                    datetime.now().isoformat(),
                    outcome,
                    reward,
                    self.current_step,
                    self.goal[0],
                    self.goal[1],
                    self.goal[2],
                    self.current_step
                ])

        info = {"coords": coords}

        return observation, reward, terminated, truncated, info
    
    def get_action_mask(self):
        """
        Return a boolean mask of valid actions.
        Mask shape must match (action_space.n,).
        """
        _, mask = self._coords_to_obs(self.possible_coords, self.goal, self.max_coords)
        return mask.astype(bool)

    def _coords_to_obs(self, coords, goal=None, max_coords=8):
        """Convert list of coordinates to a fixed-size observation vector."""
        flat = np.array([c for coord in coords for c in coord], dtype=np.float32)
        obs_coord = np.zeros((max_coords*3,), dtype=np.float32)
        obs_coord[:min(len(flat), obs_coord.shape[0])] = flat[:obs_coord.shape[0]]

        # Goal (absolute coordinate)
        goal_vec = np.array(goal, dtype=np.float32)  # shape (3,)

        # Combine into single observation vector
        obs = np.concatenate([obs_coord, goal_vec])  # shape = (max_coords*3 + 3,)

        num_valid = min(len(coords), max_coords)
        mask = np.zeros((max_coords+1,), dtype=np.float32)
        mask[:num_valid] = 1.0
        return obs, mask

if __name__ == "__main__":
    env = SimulatorEnv(
        config_path="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/config.xml",
        sim_command="./autotest -R -t",
        output_dir="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/",
        graph_path="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/graph_edges.txt",
        orig_config_path="/home/gabdelah/Work/VisibleSim/applicationsBin/autotest/orig.xml"
    )
    
    env.reset()
    # obs, reward, terminated, truncated, info = env.step((1))
    # print(f"Reward: {reward}, Coords: {obs}")