import pandas as pd
import numpy as np
import plotly.graph_objects as go

# --- Z-Layer Offset ---
def apply_z_layer_offset(points):
    # Ensure it's a list of tuples (not a set)
    if isinstance(points, set):
        points = list(points)

    points = np.array(points)
    if points.ndim != 2 or points.shape[1] != 3:
        return []  # Fail-safe in case of bad input

    even_z_mask = (points[:, 2] % 2 == 0)
    offset = np.zeros_like(points, dtype=float)
    offset[even_z_mask, 0] = -0.5
    offset[even_z_mask, 1] = -0.5
    return (points + offset).tolist()


# --- Load merged results ---
df = pd.read_csv("merged_results.csv")

# Make sure coordinates are ints (avoid "10.0" issue)
df["goal_x"] = df["goal_x"].astype(float).astype(int)
df["goal_y"] = df["goal_y"].astype(float).astype(int)
df["goal_z"] = df["goal_z"].astype(float).astype(int)

# Extract coordinates and apply z-layer offset
coords = df[["goal_x", "goal_y", "goal_z"]].values.tolist()
coords = apply_z_layer_offset(coords)
coords = np.array(coords)

# Assign colors based on avg_r
colors = np.where(df["avg_r"] >= 0, "green", "red")

# Create 3D scatter plot
fig = go.Figure(
    data=[go.Scatter3d(
        x=coords[:, 0],
        y=coords[:, 1],
        z=coords[:, 2],
        mode="markers",
        marker=dict(
            size=4,
            color=colors,
            opacity=0.8,
            line=dict(width=1, color="black")
        ),
        text=[f"({x}, {y}, {z})<br>avg_r={r:.2f}<br>success={s:.1f}%"
              for x, y, z, r, s in zip(df["goal_x"], df["goal_y"], df["goal_z"], df["avg_r"], df["success_rate(%)"])]
    )]
)

# Update layout
fig.update_layout(
    scene=dict(
        xaxis_title="X",
        yaxis_title="Y",
        zaxis_title="Z"
    ),
    title="3D Goal Coordinates (Green=Positive, Red=Negative)"
)

fig.show()