import pandas as pd
import matplotlib.pyplot as plt

# === Load CSV ===
file_path = "static_controller_jitter_test.csv"  # change path if needed
df = pd.read_csv(file_path)

# === Adjust elapsed time to start from zero ===
df["elapsed_time"] = df["elapsed time"] - df["elapsed time"].iloc[0]
topics = df["topic"].unique()

# === Use Tableau (tab10) color palette ===
colors = plt.get_cmap("tab10").colors

# === Create 3×2 subplot layout ===
fig, axes = plt.subplots(3, 2, figsize=(12, 8))
axes = axes.flatten()

for i, (topic, color) in enumerate(zip(topics, colors)):
    topic_df = df[df["topic"] == topic]
    std_dev = topic_df["value"].std()
    ax = axes[i]

    ax.plot(topic_df["elapsed_time"], topic_df["value"], color=color)
    ax.set_title(topic.replace("/metrics/", ""), fontsize=10)
    ax.set_xlabel("Elapsed Time (s)")
    ax.set_ylabel("Value")
    ax.grid(True)

    # Add standard deviation annotation
    ax.text(
        0.02, 0.95, f"σ = {std_dev:.6f}",
        transform=ax.transAxes, fontsize=9,
        verticalalignment="top",
        bbox=dict(facecolor="white", alpha=0.7)
    )

# Hide unused subplots if there are fewer than 6
for j in range(i + 1, len(axes)):
    fig.delaxes(axes[j])

# === Global figure title and layout ===
fig.suptitle("Static Teleoperation Stability Test", fontsize=14, fontweight="bold")
fig.tight_layout(rect=[0, 0, 1, 0.96])

# === Save outputs ===
plt.savefig("teleop_static_stability.png", dpi=300)
plt.savefig("teleop_static_stability.pdf")
plt.show()

