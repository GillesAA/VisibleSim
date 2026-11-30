import socket
import json
import numpy as np
import gymnasium as gym
from gymnasium import spaces


class SimulatorEnv(gym.Env):
    def __init__(self, host="127.0.0.1", port=5000, verbose=False):
        super().__init__()

        self.host = host
        self.port = port
        self.verbose = verbose

        # Connect once (persistent connection)
        if self.verbose:
            print("Connecting to simulator...")
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.connect((self.host, self.port))
        if self.verbose:
            print("Connected.")

        # protocol limits: up to 8 motion candidates + up to 3 goals
        self.max_coords = 8
        self.max_goals = 3
        self.max_actions = 11

        self.action_space = spaces.Discrete(self.max_actions)

        # observation contains world coordinates plus optional goals,
        # and we provide an action_mask for MaskablePPO
        self.observation_space = spaces.Dict({
            # motions flattened (max_coords * 3) followed by goals flattened (max_goals * 3)
            "coords": spaces.Box(
                low=-np.inf,
                high=np.inf,
                shape=((self.max_coords + self.max_goals) * 3,),
                dtype=np.float32
            ),
            "action_mask": spaces.Box(
                low=0,
                high=1,
                shape=(self.max_actions,),
                dtype=np.float32
            ),
        })

        self.current_step = 0
        self._recv_buffer = ""
        self.current_candidates = []
        self.visited_coords = set()

    # --------------------------------------------------
    # SOCKET HELPERS
    # --------------------------------------------------

    def _send(self, obj):
        msg = json.dumps(obj) + "\n"
        self.sock.sendall(msg.encode())

    def _recv(self):
        while True:
            # read until we have at least one full JSON message (newline terminated)
            while "\n" not in self._recv_buffer:
                chunk = self.sock.recv(8192).decode()
                if not chunk:
                    raise RuntimeError("Simulator disconnected")
                self._recv_buffer += chunk

            line, self._recv_buffer = self._recv_buffer.split("\n", 1)
            msg = json.loads(line)
            if isinstance(msg, dict):
                return msg

    def _normalize_response(self, response):
        motions = response.get("motions", [])
        goals = response.get("goals", [])

        valid_goals = [
            [int(c[0]), int(c[1]), int(c[2])] for c in goals if len(c) >= 3
        ]
        valid_motions = [
            [int(c[0]), int(c[1]), int(c[2])] for c in motions if len(c) >= 3
        ]
        # index->coordinate lookup used by step() to send chosen [x,y,z] to C++
        # order must match mask layout: motions first (mask=1), goals last (mask=0)
        self.current_candidates = (valid_motions + valid_goals)[:self.max_actions]

        obs_coords, action_mask = self._build_observation(valid_motions, valid_goals)

        obs = {
            "coords": obs_coords,
            "action_mask": action_mask,
        }

        reward = float(response.get("reward", 0.0))
        done = bool(response.get("terminated", response.get("done", False)))
        return obs, reward, done

    # --------------------------------------------------
    # GYM API
    # --------------------------------------------------

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)

        self._send({"cmd": "reset"})
        # Wait for reset acknowledgment (sent immediately by C++)
        while True:
            response = self._recv()
            if response.get("cmd") == "reset_ack":
                # Now wait for the initial broken_route (can take time due to stochastic breaks)
                while True:
                    response = self._recv()
                    if response.get("cmd") == "broken_route":
                        break
                break

        obs, _, _ = self._normalize_response(response)

        self.current_step = 0
        self.visited_coords = set()
        if self.verbose:
            print("Environment reset, initial observation:", obs)
        return obs, {}

    def step(self, action):
        action = int(action)
        if action < 0 or action >= len(self.current_candidates):
            raise ValueError(
                f"Action index {action} has no mapped coordinate. "
                f"Available actions: {len(self.current_candidates)}"
            )
        chosen = self.current_candidates[action]

        self._send({"cmd": "step", "action": chosen})
        response = self._recv()

        obs, reward, done = self._normalize_response(response)

        coord_key = tuple(chosen)
        if coord_key in self.visited_coords:
            reward -= 0.5
        else:
            self.visited_coords.add(coord_key)

        self.current_step += 1
        if self.verbose:
            print(
                f"Step {self.current_step}: action={chosen}, reward={reward}, done={done}"
            )

        return (
            obs,
            reward,
            done,
            False,
            {}
        )

    def close(self):
        self.sock.close()

    # --------------------------------------------------
    # OBSERVATION BUILDER
    # --------------------------------------------------

    def _build_observation(self, coords, goals):
        coords = coords[:self.max_coords]
        goals = goals[:self.max_goals]

        flat_coords = np.array(
            [c for coord in coords for c in coord],
            dtype=np.float32
        )
        flat_goals = np.array(
            [c for coord in goals for c in coord],
            dtype=np.float32
        )

        # motions section (padded to max_coords * 3)
        obs_motions = np.zeros(self.max_coords * 3, dtype=np.float32)
        obs_motions[:len(flat_coords)] = flat_coords

        # goals section appended after (padded to max_goals * 3)
        obs_goals = np.zeros(self.max_goals * 3, dtype=np.float32)
        obs_goals[:len(flat_goals)] = flat_goals

        obs_coords = np.concatenate([obs_motions, obs_goals])

        # mask: 1 for valid motion slots, 0 for goal slots (context only)
        mask = np.zeros(self.max_coords + self.max_goals, dtype=np.float32)
        mask[:len(coords)] = 1.0

        return obs_coords, mask
