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
        delta = abs(axis_data.iloc[-1] - axis_data.iloc[0])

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
    "avg_delta": [avg_delta[a] for a in ["roll", "pitch", "yaw"]]
})
summary_df.to_csv("pose_metrics_summary.csv", index=False)
print("✅ Summary saved as pose_metrics_summary.csv")

# Plot results
axes = list(results.keys())
std_values = [avg_std[a] for a in axes]
delta_values = [avg_delta[a] for a in axes]

x = range(len(axes))
width = 0.35

plt.bar([p - width/2 for p in x], std_values, width=width, label="Std Dev")
plt.bar([p + width/2 for p in x], delta_values, width=width, label="Delta (|final - first|)")

plt.xticks(x, axes)
plt.ylabel("Value (°)")
plt.title("Average Std Dev and Delta per Axis")
plt.legend()
plt.tight_layout()

# Save as PDF and show
plt.savefig("pose_metrics_summary.pdf", format="pdf")
print("✅ Chart saved as pose_metrics_summary.pdf")

plt.show()

