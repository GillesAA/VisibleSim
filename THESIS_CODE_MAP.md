# Thesis ↔ Code Map

**Fault-Tolerant Distributed Algorithms for Modular Self-Reconfigurable Robots**
Gilles Abdel Ahad, PhD thesis, Université Marie et Louis Pasteur, 2026.

This repository is a fork of [VisibleSim](https://github.com/ProgrammableMatterProject/VisibleSim), the discrete-event simulator for lattice-based modular robots. Most of the tree is upstream code. This file says which parts belong to the thesis, which chapter each part supports, and how to run it.

---

## 1. Orientation

### What belongs to the thesis

The thesis work is in the commits from `593dde59` (18 February 2025) onward, authored as `gabdelah` or `GillesAA`. Everything before that is upstream VisibleSim. To see the thesis changes:

```bash
git log --author="gabdelah\|GillesAA" --oneline
git diff 0dbeaa05 HEAD --stat -- simulatorCore
```

Commit `ac527fc4` (17 March 2025) imported about two thousand files in one go, including applications written by other people and generated screen captures. Authorship in `git log` or `git blame` for `applicationsSrc/` is therefore not a reliable guide; use this file instead.

### Repository layout

| Path | Contents |
|---|---|
| [`simulatorCore/src`](simulatorCore/src) | The simulator engine (C++). Section 4 lists the thesis changes. |
| [`applicationsSrc/<app>`](applicationsSrc) | Source of each application ("block code"), one folder per app. |
| [`applicationsBin/<app>`](applicationsBin) | Built binary, configuration files, scripts, inputs and trained policies for each app. |
| `utilities/`, `doc/` | Upstream tooling and documentation. |

### Building and running

Running `make` at the repository root builds `simulatorCore` and then every app listed in `SUBDIRS` in [`applicationsSrc/Makefile`](applicationsSrc/Makefile), writing each binary to `applicationsBin/<app>/`. Dependencies are listed in [`README.md`](README.md).

The thesis apps currently in `SUBDIRS` are `FaultTolerance`, `GraphNodeDetection`, `Graphtest`, `AstarMMmvt`, `mvtConnectivity`, `autotest` and `autotest_v2`. The scaffold implementations used in Chapter 5 are not in that list; add them to `SUBDIRS` to build them.

An app runs from its `applicationsBin` folder as `./<app> -c <configuration>.xml` (the default is `config.xml`). The flag `-t` disables graphics, `-R` runs at full speed, and `-l` writes `simulation.log`. All paths in the thesis code are relative to the folder each program is run from, so always run a program from its own folder.

For the learning code (Chapters 8 and 9) you need Python 3 with `gymnasium`, `numpy`, `pandas`, `torch`, Stable-Baselines3 2.7.0 (the version reported in Table 8.1) and a matching `sb3-contrib`; `plot_merge.py` also needs `plotly`.

---

## 2. Chapter-by-chapter map

| Chapter | Where | Status in this repository |
|---|---|---|
| 1–4, State of the art | — | No code |
| 5, Quantitative comparison of scaffolds | `scaffolding_cube`, `scaffolding_pyramid_*`, `metaModule`, `FaultTolerance`, `GraphNodeDetection` | Present, except the Scaffold-2 implementation |
| 6, Physics-based simulator (Unity) | — | Not in this repository |
| 7, Movement connectivity | `Graphtest`, `AstarMMmvt`, `mvtConnectivity`, simulator-core changes | Present |
| 8, Hybrid recovery strategy | `autotest_v2` | Present, with both trained policies |
| 9, Learned fault-tolerant navigation | `autotest` | Present, with trained policies |
| 10, Technical contributions | `autotest` (generation 1), `autotest_v2` (generation 2) | Present |

### Chapter 5 — Quantitative comparison of scaffold-based approaches

The comparison reuses the original authors' implementations.

| Thesis name | Original work | Implementation | Cube used in Section 5.6 |
|---|---|---|---|
| Scaffold-1 | Thalamy et al. (2019), thin-branch tiles | [`applicationsSrc/scaffolding_cube`](applicationsSrc/scaffolding_cube) (the `meshAssembly` code), [`scaffolding_pyramid_sync`](applicationsSrc/scaffolding_pyramid_sync), [`scaffolding_pyramid_async`](applicationsSrc/scaffolding_pyramid_async). Cube configurations for b = 6 are in [`applicationsBin/scaffolding_cube/b6`](applicationsBin/scaffolding_cube/b6). | `Pierre_cube.xml` |
| Scaffold-2 | Khawand et al. (2022), reinforced tiles | Not in this repository | `Carlita_cube.xml` |
| Scaffold-3 | Bassil et al. (2022a), meta-modules | [`applicationsSrc/metaModule`](applicationsSrc/metaModule). The hand-coded operations (Assemble, Dismantle, Transfer) are the `LocalMovement(current, next, state)` sequences in `localRules.hpp`. | `Jad_cube.xml` |

The communication-robustness experiments of Section 5.6 use two of the thesis apps. Each folder holds its own copy of the three cubes, and the copies differ between the two folders: for example, the `GraphNodeDetection` copy of `Carlita_cube.xml` has had its sandbox removed by `sandboxremoval_carlita.py`.

| Figure | Simulator code | Scripts and data |
|---|---|---|
| 5.3, fraction of modules reached by a broadcast | [`applicationsSrc/FaultTolerance`](applicationsSrc/FaultTolerance) | [`applicationsBin/FaultTolerance`](applicationsBin/FaultTolerance): `averageRun.py` repeats runs and appends the mean and standard deviation of `ReachableModules` to `scaffold_data.csv`; `reconfig.py` post-processes that table; `graphs.py` plots `normalized_module_data_high_res.png` (a copy is at the repository root). |
| 5.4, number of connected components | [`applicationsSrc/GraphNodeDetection`](applicationsSrc/GraphNodeDetection) | [`applicationsBin/GraphNodeDetection`](applicationsBin/GraphNodeDetection): `graph_output.py` repeats runs into `graph_table.csv`; `graph.py` plots. Backup tables per scaffold are in the source folder (`graph_table(scaff1...).csv`). |

To run an experiment, set the cube and the severed fraction by hand. The fraction is a literal compiled into `startup()` (`breakInterfaces(0.6)` in `FaultTolerance`, `breakInterfaces(0.001)` in `GraphNodeDetection` at the time of writing), and the Python scripts only record the `percentage` label and run the configuration file named at the bottom of each script. Each point of the 5–60 % sweep therefore means editing the literal, rebuilding, and setting the label and cube file in the script to match. In the cube files, the module flagged `isA="true"` performs the fault injection and starts the broadcast.

### Chapter 6 — A physics-based simulator for 3D Catoms

The Unity simulator is not in this repository.

<!-- If the Unity project is published elsewhere, link it here. -->

### Chapter 7 — Movement connectivity in 3D Catom structures

Three apps, in the order they were written:

| App | Thesis sections | What it does | Configurations in `applicationsBin/<app>` |
|---|---|---|---|
| [`Graphtest`](applicationsSrc/Graphtest) | 7.4–7.5 (prototype) | First version of the distributed motion-graph construction and A*, including early bridging. `graph_edges.txt` is plotted by `graphVisualization.py` and `graphVis_2.py`. Superseded by `AstarMMmvt`. | `config.xml`, `config1.xml`, `Jad_cube.xml`, `Carlita_cube.xml` |
| [`AstarMMmvt`](applicationsSrc/AstarMMmvt) | 7.3–7.7 | The main tool. The free module (`isfree` in the configuration) floods `GraphBuildMessage`; each module adds the rotations it can serve as pivot for, storing edges as (destination, pivot); `GraphMergeMessage` returns the pieces and `mergeGraphEdges()` joins them; `a_star()` plans on the result. Motion is coordinated by a traffic light: `PLSMessage` probes a pivot's light, `GLOMessage` grants a green light, and `FTRMessage` frees the light once a module has passed and releases the next one in `trafficQ`. Modules switch between the states `STATIONARY`, `FREE`, `MOVING` and `BRIDGE` (Section 7.7). Targets are read from the configuration into `targetQueue`. `graphVis_plotly.py` plots `graph_edges.txt`. | `config.xml`, `impMvt.xml`, `Jad_cube.xml`, `Jad_cube10.xml`, `Carlita_cube.xml` |
| [`mvtConnectivity`](applicationsSrc/mvtConnectivity) | 7.8 | The local detector. In `startup()` each module builds its slice `graphEdges`: the free cells around it, minus those rejected by `isBetweenOppositeOrDiagonalBlocks()`, linked when `findPivotConnectorLink()` finds a hexagonal or octagonal surface. It sends the slice in a single `FPCheckMessage`; `FPCheckMessage::handle()` in `mvtMessages.cpp` intersects the two slices and colours the receiver red when they share no passage. | `config.xml`, `mvtConDiagram.xml`, `Jad_cube.xml`, `Carlita_cube.xml` |

The motion rules of Section 7.3 are implemented in the simulator core (Section 4): `isBetweenOppositeOrDiagonalBlocks()` in `catoms3DMotionEngine.cpp` and `getAllFreeNeighborPos()` in `catoms3DBlock.cpp`.

### Chapter 8 — A hybrid strategy for robust navigation

The code is in [`applicationsSrc/autotest_v2`](applicationsSrc/autotest_v2); the scene is [`applicationsBin/autotest_v2/config.xml`](applicationsBin/autotest_v2/config.xml), the two meta-modules of Figure 8.1.

| File | Role |
|---|---|
| `autotest_v2Code.cpp`, `autotest_v2Code.hpp` | The simulator side: a TCP server on port 5000. `start()` loads the scripted route; `func()` executes it one motion at a time; `reportBrokenRoute()` opens a recovery episode; `simulationLoop()` serves `reset` and `step` requests; `computeReward()`, `gatherGraph()` and `a_star()` compute the shaping term; `resetConfiguration()` restores every module to its initial position. |
| `localrules.txt` | The scripted route, as `LocalMovement(current, next, state)` triplets relative to the leader, in the format of `metaModule/localRules.hpp`. `localrules2.txt` is a variant that the code does not load. |
| `server_env.py` | The Gymnasium client (`SimulatorEnv`). Builds the observation: 8 motion slots and 3 goal slots, flattened into a 33-value `coords` vector, plus an 11-value `action_mask`. Adds the revisit penalty. |
| `train.py` | MaskablePPO training. The hyperparameters of Table 8.1 are in `build_model()`; `--load-model` starts the second stage from the first. |
| `eval.py` | Evaluates a saved policy and prints success rate, reward mean and standard deviation, and episode length (trained-policy column of Table 8.2). |
| `test_env.py` | The "smart random" heuristic baseline of Section 8.5 (baseline column of Table 8.2). |
| `ppo_autotest_v2_agent.zip` | Policy after the first training stage. |
| `ppo_autotest_v2_agentfinetuned.zip` | Policy after the second stage (the policy of Table 8.2). |
| `check.py` | Loads the two policies and prints their parameter counts (Section 8.4.3). Run it from `applicationsSrc/autotest_v2`. |
| `BASELINE_HEURISTIC.md` | Write-up of the baseline. |
| `ARCHITECTURE_EXPLANATION.md` | An older write-up of the socket design. Its description of the reward and of the default settings no longer matches the code; trust the code and Chapter 10. |
| `logs/monitor.csv` | Stable-Baselines3 `Monitor` log of a 200,700-step training run. |
| `socket_server.py` | An early prototype with a different text protocol. Not used. |
| `include/nlohmann/json.hpp` | Vendored JSON library. |

Where each quantity of the chapter is set:

| Thesis quantity | Code |
|---|---|
| Fault injection | `breakChance = 0.1`, drawn on every `MOVING` step in `func()` |
| Goal set, k = 3 | `reportBrokenRoute()`: up to three next positions of the route, stopping after the first `WAITING` or `IN_POSITION` entry |
| Observation and mask sizes | `server_env.py`: `max_coords = 8`, `max_goals = 3`, `max_actions = 11` |
| Shaping term and step cost c₁ | `computeReward()`: difference of A* distances to the nearest goal, minus `0.5` |
| Terminal reward | `simulationLoop()`: `149.5` when the chosen cell is a goal |
| Revisit penalty c₂ | `server_env.py`, `step()`: `−0.5` |
| Step budget | `TimeLimit` wrapper, `--max-episode-steps` in `train.py` (default 10) and `eval.py` (default 20) |
| PPO hyperparameters | `train.py`, `build_model()` |

`reportBrokenRoute()` converts goals to absolute positions with the fixed offset `(14, 6, 4)`, which is the position of the leader in the committed `config.xml`. If you move the leader, change both.

#### Running the Chapter 8 pipeline

Start the simulator, which waits for a client:

```bash
cd applicationsBin/autotest_v2
./autotest_v2 -t -l
```

In a second terminal:

```bash
cd applicationsSrc/autotest_v2

# Table 8.2 with the committed policy (N = 100, T_max = 20)
python eval.py --model ppo_autotest_v2_agentfinetuned --episodes 100 --deterministic --max-episode-steps 20

# Table 8.2, heuristic baseline (100 episodes, 20 steps, set in the script)
python test_env.py

# Retraining from scratch, stage 1: 200k steps, episodes truncated at 20 steps
python train.py --timesteps 200000 --max-episode-steps 20 --save-model ppo_autotest_v2_agent

# Stage 2: 200k more steps, truncated at 10, starting from stage 1
python train.py --timesteps 200000 --max-episode-steps 10 \
    --load-model ppo_autotest_v2_agent --save-model ppo_autotest_v2_agentfinetuned
```

Restart the simulator between Python runs: it accepts a single connection and does not accept a new one after the client disconnects. Section 8.6.1 raises the step cost c₁ between the two training stages, but only the final value (`0.5` in `computeReward()`) is in the code; the stage 1 value has to be set by hand.

### Chapter 9 — Learning fault-tolerant navigation

Everything is in [`applicationsBin/autotest`](applicationsBin/autotest), except the simulator side, whose source is [`applicationsSrc/autotest`](applicationsSrc/autotest).

| File | Role |
|---|---|
| `applicationsSrc/autotest` | The simulator side. On startup, the module whose id matches `<mytag myvar="..."/>` in the configuration writes its motion catalog to `motions_<id>.txt`. |
| `SimEnv.py` | The Gymnasium environment (`SimulatorEnv`). Each step writes the chosen position into `config.xml`, runs `./autotest -R -t`, and reads `motions_1.txt`. The observation is 8 motion slots plus the goal (27 values) and a 9-value mask; the action space is `Discrete(9)`. `reset()` copies `orig.xml` over `config.xml`, draws a goal from `goals.csv`, and marks inaccessible `max(1, 10 %)` of that goal's cells from `filter_coords.csv`, removing them from both the motion catalog and the A* graph. `compute_reward()` holds the reward of Equation 9.1; episodes are truncated at 30 steps. Every run writes an `episode_outcomes_<timestamp>.csv`. |
| `astar_graph.py` | Graph parsing, A*, graph filtering and goal sampling, used by `SimEnv.py` and `negrastar.py`. |
| `graph_edges.txt` | The precomputed traversal graph used for the A* shaping term. |
| `goals.csv` | The eleven goal positions of Section 9.4.1. |
| `filter_coords.csv` | For each goal, the cells that can be made inaccessible. |
| `orig.xml` | The initial scene, restored into `config.xml` on every reset. |
| `config.xml` | The working copy that the environment rewrites at every step. |
| `rl_agent.py` | `run_random_agent()`, a smoke test of the environment loop, and `train_ppo_agent()`, the initial PPO training (see the note below). |
| `rl_agentv2.py` | Plain PPO fine-tuning: copies the weights of `ppo_autotest_agent750k(mmg)` into a new model and trains 100k steps without the KL term. |
| `rl_agentv3.py` | KL-regularized fine-tuning (Section 9.5): a `MaskablePPO` subclass adding `kl_coef × KL(π_ref ‖ π_θ)` to the loss, with β = 0.05. Continues from `ppo_autotest_agent900+200(mmg_klreg)` for 200k steps. |
| `agent_eval.py` | Evaluates a policy and prints success rate, mean reward and mean length. Defaults to `ppo_autotest_agent900+400(mmg_klreg)` over 500 episodes. |
| `negrastar.py` | Runs A* on `graph_edges.txt` to the goals in `goals.csv` and writes `astar_results.csv`, the reference for Section 9.4.2. |
| `log_merge.py`, `plot_merge.py`, `avgl.py` | Post-processing: `log_merge.py` joins an evaluation monitor log with an episode-outcomes file into `merged_results.csv` (input file names are set in the script), `plot_merge.py` plots it, and `avgl.py` averages episode lengths. |

Eight trained policies are committed alongside the scripts. In their names, `a+b` means `a` steps of training followed by `b` steps of fine-tuning, and `klreg` marks KL-regularized fine-tuning with `rl_agentv3.py`. The scripts save under generic names (`ppo_autotest_agent`, `ppo_autotest_agent(mmgrr)`, `ppo_autotest_agent(mmg_klreg)`); the step counts were added to the file names by hand.

<!-- TODO: document the tags ftg, mmg, mmgd and mmgrr, and which file produced the results of Sections 9.4 and 9.5. -->

#### Running the Chapter 9 pipeline

```bash
make                       # builds applicationsBin/autotest/autotest
cd applicationsBin/autotest
./autotest -R -t           # once: creates motions_1.txt, which SimEnv reads when it is constructed
python agent_eval.py       # evaluates ppo_autotest_agent900+400(mmg_klreg) over 500 episodes
python rl_agentv3.py       # KL-regularized fine-tuning, 200k steps
```

Three things to know before training:

- `train_ppo_agent()` in `rl_agent.py` resumes from `./checkpoints/ppo_pathfinder_30000_steps300k`, which is not in the repository. To train from scratch, replace the `MaskablePPO.load(...)` call on line 97 with a new `MaskablePPO("MultiInputPolicy", env, ...)`.
- As committed, every episode whose goal has entries in `filter_coords.csv` marks at least one cell inaccessible. For the fault-free training of Section 9.4, pass `remove_fraction=0` and `min_remove=0` in the two calls to `define_goal_and_filter_list()` in `SimEnv.py`.
- Each step launches a new simulator process, so expect roughly 100 ms per step (Section 10.4.2).

### Chapter 10 — Technical contributions

| | Generation 1: file-mediated | Generation 2: socket-based |
|---|---|---|
| Simulator side | [`applicationsSrc/autotest`](applicationsSrc/autotest) | [`applicationsSrc/autotest_v2/autotest_v2Code.cpp`](applicationsSrc/autotest_v2/autotest_v2Code.cpp) |
| Python side | [`applicationsBin/autotest/SimEnv.py`](applicationsBin/autotest/SimEnv.py) | [`applicationsSrc/autotest_v2/server_env.py`](applicationsSrc/autotest_v2/server_env.py) |
| Used for | Chapter 9 | Chapter 8 |

The generation 2 protocol (Figure 10.3) is newline-delimited JSON over TCP port 5000. The client sends `{"cmd":"reset"}`; the server answers `{"cmd":"reset_ack"}` at once, replays the script until a fault occurs, then sends `{"cmd":"broken_route","motions":[...],"goals":[...]}`. The client then sends `{"cmd":"step","action":[x,y,z]}`; the server teleports the module and answers with the new `motions`, `goals` and `reward`, or with `{"reward":149.5,"terminated":true}` when the chosen cell is a goal.

---

## 3. Other applications in the build list

`e1_flooding` and `myApp` are VisibleSim exercises on Blinky Blocks, and `C3DDemo` is an early 3D Catom motion demo; none of them is used in the thesis. The archives `applicationsSrc/*_<timestamp>.zip` are snapshots of earlier versions of some apps. Every other folder in `applicationsSrc` is upstream code.

---

## 4. Changes to the simulator core

All paths are relative to `simulatorCore/src`.

| File | Change |
|---|---|
| `robots/catoms3D/catoms3DMotionEngine.{h,cpp}` | Adds `isBetweenOppositeOrDiagonalBlocks()` (two overloads) and calls it in `findPivotLinkPairsForTargetCell()` to skip cells a module cannot occupy; replaces the `relReachablePosition` table. |
| `robots/catoms3D/catoms3DBlock.{h,cpp}` | Adds `getAllFreeNeighborPos()`. Declares `getMotionsFromFreePositions()`, whose implementation is commented out. |
| `robots/catoms3D/catoms3DBlockCode.cpp` | Removes a second `onMotionEnd()` call on `EVENT_TELEPORTATION_END`; `BlockCode` already dispatches it, so teleports now trigger `onMotionEnd()` once. |
| `math/cell3DPosition.h` | Adds `Cell3DPosition::Hash` for unordered containers. |
| `grid/cell3DPosition.{h,cpp}` | A copy of the position class under `grid/`, included by some apps. |
| `base/simulator.cpp` | `startSimulation()` enters the GLUT main loop only once (`firstStart`); the destructor also frees `xmlBlockListNode` and the scheduler. |
| `grid/lattice.{h,cpp}` | `DoubleInsertionException` reports the id of the block being inserted. |
| `robots/catoms3D/catoms3DMotionRules.{h,cpp}` | `getBlockingCellsList()` made `const`. |
| `base/world.cpp`, `base/blockCode.cpp`, `motion/teleportationEvents.cpp`, `robots/catoms3D/catoms3DSimulator.cpp`, `robots/catoms3D/catoms3DGlBlock.cpp` | Logging and comment changes only. |

---

## 5. What is not in this repository

| Not included | Consequence |
|---|---|
| The Unity project of Chapter 6. | Chapter 6 cannot be rerun. |
| The Scaffold-2 implementation (Khawand et al., 2022). | The Scaffold-2 column of Table 5.1 cannot be rerun; its cube for Section 5.6 is included. |
| The checkpoint that `rl_agent.py` resumes from. | Initial Chapter 9 training needs the one-line change described above. |
| Raw results: episode-outcome logs, evaluation monitor logs, `merged_results.csv`, `astar_results.csv`. | Left out on purpose; rerun the scripts to regenerate them. |
| Fixed random seeds. `autotest_v2` seeds its fault generator from `std::random_device`, and the Python scripts set no seed. | No run is exactly repeatable. |
