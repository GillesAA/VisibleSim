import pandas as pd
import random

# -------------------------
# Step 1: Load the two CSVs
# -------------------------
file1 = pd.read_csv("./eval_logs.monitor.csv", names=["r","l","t"])
file2 = pd.read_csv("./episode_outcomes_20250920_170540.csv", names=["timestamp", "outcome", "reward", "steps", "goal_x", "goal_y", "goal_z", "episode_num"])

print(f"File1 shape: {file1.shape}")
print(f"File2 shape: {file2.shape}")

# ---------------------------------
# Step 2: Reset index for alignment
# ---------------------------------
file1 = file1.reset_index(drop=True)
file2 = file2.reset_index(drop=True)

# ----------------------------
# Step 3: Ensure r is numeric
# ----------------------------
file1["r"] = pd.to_numeric(file1["r"], errors="coerce")

# ------------------------
# Step 4: Combine CSVs
# ------------------------
df = pd.concat([file1, file2], axis=1)

# ------------------------
# Step 5: Group by coordinates
# ------------------------
grouped = df.groupby(["goal_x", "goal_y", "goal_z"])

# ------------------------
# Step 6: Compute metrics
# ------------------------
avg_r = grouped["r"].mean()
success_rate = grouped["outcome"].apply(lambda outcomes: (outcomes == "GOAL_REACHED").sum() / len(outcomes) * 100)

# Merge into a single DataFrame
result = pd.DataFrame({
    "avg_r": avg_r,
    "success_rate(%)": success_rate,
    "trials": grouped.size()
}).reset_index()

# Sort nicely
result = result.sort_values(by=["goal_x", "goal_y", "goal_z"]).reset_index(drop=True)

# ------------------------
# Step 7: Save merged results
# ------------------------
result.to_csv("merged_results.csv", index=False)
print("✅ Results saved to merged_results.csv")
print(result)

# -----------------------------------
# Step 8: Split into negative/positive
# -----------------------------------
neg_group = result[result["avg_r"] < 0].reset_index(drop=True)
pos_group = result[result["avg_r"] >= 0].reset_index(drop=True)

# Store groups in a dictionary for later use
reward_groups = {
    "negative": neg_group,
    "positive": pos_group
}

# Save each group to CSV
neg_group.to_csv("negative_rewards.csv", index=False)
pos_group.to_csv("positive_rewards.csv", index=False)

print("✅ Negative reward group saved to negative_rewards.csv")
print(neg_group)
print("\n✅ Positive reward group saved to positive_rewards.csv")
print(pos_group)

# -----------------------------------
# Step 9: Example of biased sampling
# -----------------------------------
# Example: 70% chance to pick positive, 30% negative
group_choice = random.choices(
    population=["positive", "negative"],
    weights=[0.7, 0.3],
    k=1
)[0]

# Pick a random coordinate from the chosen group
chosen_coord = reward_groups[group_choice].sample(n=1)
print(f"\n🎯 Chosen coordinate from {group_choice} group:\n", chosen_coord)
