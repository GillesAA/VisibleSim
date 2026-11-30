import pandas as pd
import numpy as np
import time
from astar_graph import astar, parse_graph_file

# Load negative reward coordinates
neg_coords = pd.read_csv("goals.csv")
graph_path = "./graph_edges.txt"

# Fixed start position
start = (10, 6, 4)

# Loop through each goal and run A*
results = []

for _, row in neg_coords.iterrows():
    goal = (int(float(row["goal_x"])),
            int(float(row["goal_y"])),
            int(float(row["goal_z"])))
    
    # Time the A* execution
    t0 = time.time()
    try:
        graph = parse_graph_file(graph_path)
        path, dist = astar(start, goal, graph)  # <-- replace graph with your actual graph object
        elapsed = time.time() - t0
        
        results.append({
            "start": start,
            "goal": goal,
            "found": path is not None,
            "path_length": len(path) if path else None,
            "dist": dist if path else None,
            "time_sec": elapsed
        })
    except Exception as e:
        results.append({
            "start": start,
            "goal": goal,
            "found": False,
            "path_length": None,
            "dist": None,
            "time_sec": None,
            "error": str(e)
        })

# Convert to DataFrame
results_df = pd.DataFrame(results)

# Save results to CSV
results_df.to_csv("astar_results.csv", index=False)

print("✅ A* evaluation complete. Results saved to astar_results.csv")
print(results_df)
