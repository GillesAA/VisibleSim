# Smart-Random Baseline Heuristic: Research Paper Format

## 1. Problem Formulation

We define the robotic motion planning task as a Markov Decision Process (MDP) with the following components:

- **State space** $\mathcal{S}$: Robot configuration with available motion candidates
- **Action space** $\mathcal{A}(s)$: Valid motions from state $s$
- **Goal state** $s_g$: Target configuration reached upon success
- **Observation** $o_t = (C_t, G_t, M_t)$:
  - $C_t \in \mathbb{R}^{8 \times 3}$: Candidate motion coordinates (up to 8)
  - $G_t \in \mathbb{R}^{3 \times 3}$: Goal coordinates (up to 3)
  - $M_t \in \{0,1\}^{11}$: Binary action mask (valid = 1, invalid = 0)

## 2. The Smart-Random Baseline Policy

### 2.1 Core Strategy

We propose a hierarchical decision-making policy $\pi_{\text{baseline}}$ that balances goal-directed behavior with exploration. The policy maintains episode-level memory of visited coordinates to encourage discovery while allowing strategic revisits to avoid entrapment.

### 2.2 Formal Definition

Define:
- $A_{\text{valid}} = \{a \in \mathcal{A}(s) \mid M_a = 1\}$: Set of valid actions at timestep $t$
- $V_t \subseteq \mathbb{R}^3$: Set of coordinates visited up to timestep $t$
- $A_{\text{fresh}}(t) = \{a \in A_{\text{valid}} \mid \text{coord}(a) \notin V_t\}$: Fresh (unvisited) actions
- $d(\cdot, \cdot)$: Euclidean distance in 3D space
- $g^* = \arg\min_{g \in G_t} d(0, g)$: Nearest visible goal (agent at origin)

The policy $\pi_{\text{baseline}}$ selects action $a_t$ according to the following cascade:

$$
a_t = \begin{cases}
\arg\max_{a \in A_{\text{valid}}} \mathbf{1}[\text{coord}(a) \in G_t] & \text{if goal reachable} \\
\text{sample}(A_{\text{greedy}}^{\text{fresh}}) & \text{if } A_{\text{greedy}}^{\text{fresh}} \neq \emptyset \\
\text{sample}(A_{\text{greedy}}) & \text{if } A_{\text{greedy}} \neq \emptyset \text{ and } A_{\text{greedy}}^{\text{fresh}} = \emptyset \\
\text{sample}(A_{\text{fresh}}) & \text{if } A_{\text{fresh}} \neq \emptyset \text{ and } A_{\text{greedy}} = \emptyset \\
\text{sample}(A_{\text{valid}}) & \text{otherwise}
\end{cases}
$$

where:
- $A_{\text{greedy}}^{\text{fresh}} = \{a \in A_{\text{fresh}} \mid d(\text{coord}(a), g^*) < d(0, g^*)\}$
- $A_{\text{greedy}} = \{a \in A_{\text{valid}} \mid d(\text{coord}(a), g^*) < d(0, g^*)\}$
- $\text{sample}(\cdot)$ denotes uniform random sampling from a set

### 2.3 Key Design Principles

#### Priority 1: Immediate Goal Capture
If a goal coordinate is directly reachable through a valid action, it is selected immediately without hesitation. This ensures the agent exploits obvious solutions.

$$
\text{if} \ \exists a \in A_{\text{valid}} : \text{coord}(a) \in G_t \Rightarrow \text{select } a
$$

#### Priority 2: Greedy Exploration of Fresh Actions
The agent prefers to explore unvisited coordinates that reduce distance to the nearest goal. This balances discovery with goal-directedness.

$$
A_{\text{greedy}}^{\text{fresh}} = \{a \in A_{\text{fresh}} \mid d(\text{coord}(a), g^*) < d(0, g^*)\}
$$

If such actions exist, one is selected uniformly at random.

#### Priority 3: Greedy Fallback (Allow Revisits)
If no fresh distance-reducing actions remain, the agent allows revisits to distance-reducing actions. This prevents artificial dead-ends caused by hard no-revisit constraints.

$$
\text{if} \ A_{\text{greedy}}^{\text{fresh}} = \emptyset \ \text{and} \ A_{\text{greedy}} \neq \emptyset \Rightarrow \text{sample}(A_{\text{greedy}})
$$

#### Priority 4: Undirected Fresh Exploration
If the goal is not visible or no greedy distance-reducing action exists, the agent explores fresh unvisited actions randomly.

#### Priority 5: Random Fallback
Only in rare cases where all valid actions have been visited does the agent sample uniformly from all valid actions, allowing revisits as a last resort.

### 2.4 Episode Memory and Termination

The visited set is updated after each action selection:
$$
V_{t+1} = V_t \cup \{\text{coord}(a_t)\}
$$

Episodes terminate upon one of three conditions:
1. **Success**: Agent reaches goal coordinate ($\text{coord}(a_t) = g$ for some $g \in G_t$)
2. **Step limit exceeded**: Timestep $t$ exceeds maximum episode steps
3. **No valid actions**: $A_{\text{valid}} = \emptyset$ (all motions failed or masked)

Note: Unlike hard no-revisit baselines, this policy does \textit{not} truncate early due to empty $A_{\text{fresh}}$, ensuring fairness with learned agents.

## 3. Pseudocode

```
Algorithm 1: Smart-Random Baseline Policy
Input: observation o = (C, G, M), visited set V, agent_pos = [0, 0, 0]
Output: action a

1.  A_valid ← {a : M[a] == 1}
2.  if A_valid == ∅ then
3.      return EPISODE_FAIL
4.  end if
5.
6.  // Check for immediate goal
7.  for each g in G do
8.      for each a in A_valid do
9.          if coord(a) == g then
10.             V ← V ∪ {g}
11.             return a
12.         end if
13.     end for
14. end for
15.
16. // Compute fresh and greedy subsets
17. A_fresh ← {a ∈ A_valid : coord(a) ∉ V}
18. g_nearest ← arg min_g∈G distance(agent_pos, g)
19. A_greedy_fresh ← {a ∈ A_fresh : distance(coord(a), g_nearest) < distance(agent_pos, g_nearest)}
20. A_greedy ← {a ∈ A_valid : distance(coord(a), g_nearest) < distance(agent_pos, g_nearest)}
21.
22. // Hierarchical selection
23. if A_greedy_fresh ≠ ∅ then
24.     a ← UniformSample(A_greedy_fresh)
25. else if A_greedy ≠ ∅ then
26.     a ← UniformSample(A_greedy)
27. else if A_fresh ≠ ∅ then
28.     a ← UniformSample(A_fresh)
29. else
30.     a ← UniformSample(A_valid)
31. end if
32.
33. V ← V ∪ {coord(a)}
34. return a
```

## 4. Comparison with Learned Policy (PPO)

### Similarities
- Both policies observe the same state space: candidate coordinates, goals, and action mask
- Both policies output a discrete action $a \in \{0, 1, \ldots, 10\}$
- Both allow coordinate revisits (with penalties applied by the environment)
- Both are evaluated on the same environment and metrics

### Differences

| Aspect | Smart-Random Baseline | PPO Learned Policy |
|--------|----------------------|-------------------|
| **Learning** | Hand-crafted heuristic | End-to-end neural network |
| **Adaptation** | Fixed rule-set; no learning | Learns from reward signal |
| **Exploration** | Uniform sampling within greedy set | Stochastic policy (trained) |
| **Generalization** | Limited to task structure assumptions | Potential for broader generalization |
| **Computational cost** | O(n) per step (simple comparisons) | O(1) forward pass (amortized) |
| **Epistemic advantage** | Transparent decision-making | Black-box decisions |

## 5. Metrics

For each episode, we record:
- **Episode reward** $R_{\text{ep}} = \sum_{t=0}^{T} r_t$
- **Episode length** $L_{\text{ep}} = T$ (number of steps)
- **Success indicator** $I_{\text{success}} = \mathbf{1}[\text{goal reached}]$
- **Visited coordinates** $|V_T|$ at termination

Aggregate metrics across $N$ episodes:
- Success rate: $\frac{1}{N} \sum_i I_{\text{success}, i}$
- Mean return: $\bar{R} = \frac{1}{N} \sum_i R_{\text{ep}, i}$
- Mean episode length: $\bar{L} = \frac{1}{N} \sum_i L_{\text{ep}, i}$
- Mean visited coordinates (on success): $\bar{V} = \frac{1}{N_{\text{success}}} \sum_{i \in \text{success}} |V_{T,i}|$

## 6. Motivation for Soft Revisit Policy

Hard no-revisit constraints can create artificial dead-ends: an agent choosing a suboptimal coordinate early (e.g., a corridor with no exit) becomes permanently trapped and cannot backtrack. 

By allowing revisits with the same -0.5 penalty applied to the learned agent, we ensure:
1. The baseline can escape local entrapment
2. Fair comparison: both agents face identical reward structure
3. Realistic modeling: real systems do allow backtracking

This design choice balances algorithmic simplicity with empirical fairness.

