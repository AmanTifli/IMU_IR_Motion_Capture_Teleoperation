import pandas as pd
import matplotlib.pyplot as plt
import glob
import os

# Collect all CSV files in the current directory
csv_files = glob.glob("*.csv")

results = {"roll": {"std": [], "delta": []},
           "pitch": {"std": [], "delta": []},
           "yaw": {"std": [], "delta": []}}

for file in csv_files:
    df = pd.read_csv(file)

    # Check if the expected columns exist
    if "topic" not in df.columns or "value" not in df.columns:
        print(f"Skipping {file}: missing 'topic' or 'value' column.")
        continue

    # For each axis
    for axis in ["roll", "pitch", "yaw"]:
        topic_pattern = f"/metrics/tf_tool0.{axis}"
        axis_data = df[df["topic"] == topic_pattern]["value"]

        if axis_data.empty:
            continue

        std = axis_data.std()
        # Average absolute deviation from the first point
        delta = (axis_data - axis_data.iloc[0]).abs().mean()

        results[axis]["std"].append(std)
        results[axis]["delta"].append(delta)

# Compute averages across all files
avg_std = {axis: sum(values["std"]) / len(values["std"]) if values["std"] else 0
           for axis, values in results.items()}
avg_delta = {axis: sum(values["delta"]) / len(values["delta"]) if values["delta"] else 0
             for axis, values in results.items()}

# Save numeric summary
summary_df = pd.DataFrame({
    "axis": ["roll", "pitch", "yaw"],
    "avg_std": [avg_std[a] for a in ["roll", "pitch", "yaw"]],
    "avg_mean_abs_delta": [avg_delta[a] for a in ["roll", "pitch", "yaw"]]
})
summary_df.to_csv("pose_metrics_summary.csv", index=False)
print("✅ Summary saved as pose_metrics_summary.csv")

# Plot results
axes = list(results.keys())
std_values = [avg_std[a] for a in axes]
delta_values = [avg_delta[a] for a in axes]

x = range(len(axes))
width = 0.35

fig, ax = plt.subplots()
bars1 = ax.bar([p - width/2 for p in x], std_values, width=width, label="Std Dev")
bars2 = ax.bar([p + width/2 for p in x], delta_values, width=width, label="Mean |Δ from start|")

# Add value labels above bars
for bars in [bars1, bars2]:
    for bar in bars:
        height = bar.get_height()
        ax.text(
            bar.get_x() + bar.get_width() / 2,
            height,
            f"{height:.4f}",
            ha="center",
            va="bottom",
            fontsize=9
        )

ax.set_xticks(x)
ax.set_xticklabels(axes)
ax.set_ylabel("Value (°)")
ax.set_title("Average Std Dev and Mean Absolute Delta per Axis")
ax.legend()
ax.grid(True, linestyle='--', alpha=0.6)
plt.tight_layout()

# Save as PDF and show
plt.savefig("pose_metrics_summary.pdf", format="pdf")
print("✅ Chart saved as pose_metrics_summary.pdf")

plt.show()

