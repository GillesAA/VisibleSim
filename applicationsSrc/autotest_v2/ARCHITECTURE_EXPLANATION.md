# VisibleSim V2 Architecture: A Research Overview

## The Problem We Solved

We wanted to train a reinforcement learning (RL) agent to control modular robots and recover from failures. The robot needs to choose which coordinate to move to next in order to reach a goal position.

The old system (V3) used a simulator that was tightly coupled with the training process, making it slow and difficult to scale. We redesigned it from scratch (V2) to be faster, simpler, and more suitable for research.

---

## The Old Approach (V3: SimEnv + rl_agentv3.py)

### How It Worked

1. **Each training run spawned a new simulator process**: Every time we started training, the Python code launched a C++ simulator in the background as a subprocess.

2. **Communication via files**: The simulator and Python talked to each other by reading and writing files:
   - Python wrote the robot configuration to an XML file
   - Ran the simulator, which produced a "motions" text file listing available moves
   - Python read the file, fed it to the agent, got an action back
   - Updated the XML file with the new robot position
   - Repeated for the next step

3. **Rewards based on path planning**: The agent's reward wasn't just "did you reach the goal?" Instead, we used an A* pathfinding algorithm (precomputed on a graph) to estimate: "Are you getting closer to the goal?" This helped the agent learn faster, but it also made the reward "artificial" and tied to our hand-coded knowledge of the environment.

4. **Deterministic failures**: When the simulator encountered a "break" (a failed motion), we had already decided which breaks to simulate and in what order.

### Problems with This Approach

- **Slow**: File I/O (reading/writing XML, motions_*.txt) added 100+ milliseconds per step. With thousands of steps per episode, this added up.
- **Not scalable**: One training run = one simulator instance. To train multiple models in parallel, we needed multiple simulators running, each taking significant CPU and disk resources.
- **Biased rewards**: The A* heuristic masked the real learning problem. The agent wasn't learning to handle unexpected failures—it was learning a pre-computed path.
- **Hard to test**: Difficult to compare a trained model against baselines or random agents in a fair way.

---

## The New Approach (V2: Socket-Based Server)

### Architecture Overview

We completely rewrote the system using a **client-server model**:

1. **The C++ simulator is a persistent server** that listens for commands over the network (using a socket on port 5000).

2. **Python training code is a client** that sends commands and receives observations.

3. **Communication via JSON over TCP**: Much faster and cleaner than file I/O.

### How V2 Works Step-by-Step

#### Step 1: Starting the Simulator
```
$ ./autotest_v2 -l -t
```
This launches the C++ simulator as a server. It sits and waits for Python to connect.

#### Step 2: Python Connects
```python
env = SimulatorEnv()  # Connects to localhost:5000
```
The Python environment establishes a persistent socket connection to the simulator.

#### Step 3: Resetting an Episode
```python
obs, info = env.reset()
```

**Python sends:**
```json
{"cmd": "reset"}
```

**C++ responds immediately with:**
```json
{"cmd": "reset_ack"}
```

**Later, C++ sends the initial observation** (which may take a moment if the simulator needs to generate a stochastic failure):
```json
{
  "cmd": "broken_route",
  "motions": [[x1, y1, z1], [x2, y2, z2], ...],
  "goals": [[gx, gy, gz], ...],
  "reward": -0.1,
  "terminated": false
}
```

**Key insight**: The reset acknowledgment comes back immediately, so Python doesn't hang waiting for the (potentially slow) failure generation.

#### Step 4: Taking an Action
```python
action = agent.predict(obs)  # Agent decides which coordinate to go to
obs, reward, done, truncated, info = env.step(action)
```

**Python sends:**
```json
{"cmd": "step", "action": [x, y, z]}
```

**C++ executes the motion and responds:**
```json
{
  "cmd": "broken_route",
  "motions": [[...], ...],
  "goals": [[...], ...],
  "reward": 1.0,
  "terminated": true
}
```

#### Step 5: Observation Format

The Python environment converts the C++ response into a standardized observation:

```python
obs = {
    "coords": [x1, y1, z1, x2, y2, z2, ..., gx, gy, gz, ...],  # All coordinates flattened
    "action_mask": [1.0, 1.0, 1.0, 0.0, 0.0, 0.0, ...]        # 1 = valid action, 0 = invalid
}
```

**Why the mask?** The agent can only move to certain coordinates (motions), not to goals. The mask tells the agent which actions are valid. This constrains the policy so it doesn't waste time learning illegal moves.

### Reward Design in V2

The C++ simulator computes a simple reward:
- **+1** when the agent reaches a goal
- **-0.1** for each step taken (encourages efficiency)

The Python environment adds one more penalty:
- **-0.5** if the agent moves to a coordinate it's already visited (encourages exploration)

This is much simpler than V3, but it works because the agent learns directly from the environment without heuristic guidance.

---

## How Training Works (train.py)

The training script uses **Stable-Baselines3** (a popular RL library) to train a policy using the Masked PPO algorithm:

1. **Initialize the environment** connected to the socket server
2. **Wrap it with safety layers**:
   - TimeLimit: Stop episodes after 20 steps (configurable)
   - ActionMasker: Prevent invalid actions
   - Monitor: Log episode rewards and lengths
3. **Train the policy** for 200,000 timesteps (environment interactions)
4. **Save checkpoints** every 10,000 steps
5. **Print training statistics** every 5,000 steps

The agent learns a policy that maps observations (robot positions + goal positions) → best action to take.

---

## Evaluating a Trained Model (eval.py)

After training, we test the agent:

```bash
python eval.py --model ppo_autotest_v2_agent --episodes 50 --deterministic
```

This runs 50 test episodes and reports:
- **Success rate**: How often did the agent reach the goal?
- **Average reward**: How good were the episodes?
- **Average episode length**: How many steps did it take?

---

## Comparing Against a Random Baseline (test_env.py)

We also have a simple random agent that:
1. If a goal is visible, goes toward it
2. Otherwise, randomly picks a move that gets closer to the goal
3. If no such move exists, picks any random valid move

This serves as a baseline. If the trained agent does much better, that proves it actually learned something.

---

## Key Differences: V2 vs V3

| Aspect | V3 | V2 |
|--------|----|----|
| **Communication** | Files on disk | Network socket |
| **Speed per step** | ~100ms | ~1-5ms |
| **Simulator instances** | One per training run | One server, many clients |
| **Reward shaping** | A* pathfinding heuristic | Simple environment feedback |
| **Failure generation** | Pre-determined | Stochastic (realistic) |
| **Scalability** | Poor (disk I/O bottleneck) | Good (can handle multiple RL workers) |
| **Code clarity** | Complex coupling | Clean separation |

---

## Why V2 is Better for Research

### 1. **Speed**
V2 is 20-50× faster per step because socket communication is far more efficient than disk I/O. This means:
- Training takes less wall-clock time
- We can run more experiments
- We can test more hyperparameter configurations

### 2. **Fairness of Learning**
V3 used A* pathfinding to guide the reward, which means the agent was learning a "biased" solution. V2 lets the agent learn directly from raw observations and simple rewards. This is more scientific because:
- We're not sneaking in domain knowledge via the reward function
- The agent must learn genuine problem-solving
- Results are more reproducible and less dependent on our heuristics

### 3. **Realistic Failure Handling**
V2 generates failures stochastically (randomly), which mirrors real robot behavior. The agent must learn to handle *unexpected* problems, not just pre-scripted scenarios.

### 4. **Scalability**
One C++ server can serve many Python training processes simultaneously. This opens the door to:
- Distributed training (multiple RL workers training in parallel)
- Better resource utilization
- Easy comparison of different learning algorithms

### 5. **Modularity**
The simulator and training code are now completely decoupled. We can:
- Swap out the RL algorithm (replace MaskablePPO with DQN, A3C, etc.) without touching the C++ code
- Modify the reward function without recompiling anything
- Test different network architectures easily

### 6. **Ease of Evaluation**
We now have clean, reproducible evaluation scripts (eval.py for trained agents, test_env.py for baselines). This makes research comparison transparent.

---

## Summary

**V3** was a proof-of-concept that worked but was slow and used artificial rewards to guide learning.

**V2** is a clean, fast, research-ready system that:
- Uses a socket-based server-client architecture
- Provides simple, honest rewards
- Supports stochastic, realistic failures
- Scales to multiple training workers
- Separates concerns cleanly

This makes V2 suitable for rigorous research: fast enough to iterate quickly, fair enough to trust the results, and scalable enough to tackle larger problems.
