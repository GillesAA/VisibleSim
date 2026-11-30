import re, math, heapq, os, random
from typing import Dict, Tuple, List, Optional
import pandas as pd

Coord = Tuple[int,int,int]
Graph = Dict[Coord, List[Coord]]

def parse_graph_text(text: str) -> Graph:
    graph: Graph = {}
    for line in text.splitlines():
        line = line.strip()
        if not line or not line.startswith("From"):
            continue
        m = re.match(r"From\s*\(([^)]+)\)\s*to:\s*(.*)", line)
        if not m:
            continue
        src_str = m.group(1)
        neighbors_str = m.group(2)
        src = tuple(int(x.strip()) for x in src_str.split(","))
        neigh = [tuple(int(x) for x in t.split(",")) for t in re.findall(r"\(([^)]+)\)", neighbors_str)]
        graph[src] = neigh
    return graph

def parse_graph_file(path: str) -> Graph:
    with open(path, "r", encoding="utf-8") as f:
        text = f.read()
    return parse_graph_text(text)

def euclidean(a: Coord, b: Coord) -> float:
    return math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2 + (a[2]-b[2])**2)

def astar(start: Coord, goal: Coord, graph: Graph, heuristic=euclidean) -> Tuple[Optional[List[Coord]], Optional[int]]:
    if start not in graph:
        print(f"Warning: start {start} not in graph nodes.")
    if goal not in graph:
        print(f"Warning: goal {goal} not in graph nodes. (It might be present only as a neighbor.)")
    open_set = []
    g_scores = {start: 0}
    parents = {start: None}
    heapq.heappush(open_set, (heuristic(start, goal), 0, start))
    closed = set()
    while open_set:
        f, g, current = heapq.heappop(open_set)
        if current in closed:
            continue
        if current == goal:
            path = []
            node = current
            while node is not None:
                path.append(node)
                node = parents.get(node)
            path.reverse()
            return path, g_scores[current]
        closed.add(current)
        neighbors = graph.get(current, [])
        for nb in neighbors:
            tentative_g = g_scores[current] + 1
            if nb in g_scores and tentative_g >= g_scores[nb]:
                continue
            g_scores[nb] = tentative_g
            parents[nb] = current
            fscore = tentative_g + heuristic(nb, goal)
            heapq.heappush(open_set, (fscore, tentative_g, nb))
    return None, None

def filter_graph(graph: dict, to_remove: set) -> dict:
    """
    Returns a new graph with nodes in `to_remove` removed,
    as well as edges that lead to or from those nodes.
    """
    filtered = {}
    for node, neighbors in graph.items():
        if node in to_remove:
            continue  # skip the node entirely
        filtered_neighbors = [n for n in neighbors if n not in to_remove]
        filtered[node] = filtered_neighbors
    return filtered


def choose_random_goal(graph: Graph, start: Optional[Coord] = None) -> Optional[Coord]:
    """
    Choose a random goal node that is 'accessible':
    - Has at least one neighbor (outgoing edge).
    - Appears at least once in another node's neighbor list (incoming edge).
    """
    incoming_nodes = {nb for neighbors in graph.values() for nb in neighbors}

    candidates = [node for node, neighbors in graph.items() if neighbors and node in incoming_nodes]

    if start is not None:
        candidates = [node for node in candidates if node != start]

    if not candidates:
        return None
    return random.choice(candidates)


def choose_random_goal_from_file_bias(
    csv_path: str = "merged_results.csv"
) -> Optional[Tuple[int, int, int]]:
    """
    Choose a random goal coordinate (goal_x, goal_y, goal_z) with bias:
    - 70% chance to pick from negative avg_r group
    - 30% chance to pick from positive avg_r group
    
    Loads and processes the merged_results.csv internally.
    Returns None if no goals are available.
    """
    try:
        result = pd.read_csv(csv_path)
    except FileNotFoundError:
        print(f"⚠️ File not found: {csv_path}")
        return None
    
    # Split groups
    neg_group = result[result["avg_r"] < 0].reset_index(drop=True)
    pos_group = result[result["avg_r"] >= 0].reset_index(drop=True)
    
    if neg_group.empty and pos_group.empty:
        return None  # No goals available
    
    # Choose group with bias (70% negative, 30% positive)
    group_choice = random.choices(
        population=["negative", "positive"],
        weights=[0.7, 0.3],
        k=1
    )[0]
    
    # If chosen group is empty, fallback to the other
    if group_choice == "negative" and neg_group.empty:
        group_choice = "positive"
    elif group_choice == "positive" and pos_group.empty:
        group_choice = "negative"
    
    # Pick random row
    chosen = (neg_group if group_choice == "negative" else pos_group).sample(n=1).iloc[0]
    
    # Return as tuple of ints
    return (
    int(float(chosen["goal_x"])),
    int(float(chosen["goal_y"])),
    int(float(chosen["goal_z"])))

def choose_random_goal_from_file(    
    csv_path: str = "merged_results.csv"
) -> Optional[Tuple[int, int, int]]:

    try:
        result = pd.read_csv(csv_path, comment="#")
    except FileNotFoundError:
        print(f"⚠️ File not found: {csv_path}")
        return None
    
    chosen = result.sample(n=1).iloc[0]
    return (
        int(float(chosen["goal_x"])),
        int(float(chosen["goal_y"])),
        int(float(chosen["goal_z"]))
    )



if __name__ == "__main__":
    path = "graph_edges.txt"
    if os.path.exists(path):
        print(f"Loading graph from {path}...")
        graph = parse_graph_file(path)
        print(f"Loaded graph with {len(graph)} source nodes (entries).")
        start = (10,6,4)
        print(f"Choosing random goal different from start {start} ...")
        random_goal = choose_random_goal_from_file("./merged_results.csv")
        print(f" Chosen random goal: {random_goal}")
        goal = (17,5,6)
        print(f"Attempting A* from {start} to {random_goal} ...")
        path, cost = astar(start, random_goal, graph)
        if path:
            print(f"Found path of length {len(path)-1} (cost {cost}):\n{path}")
        else:
            print("No path found for that example. Try different coordinates.")
    else:
        print("graph_edges.txt not found. Place the file in the same folder as this script.")
