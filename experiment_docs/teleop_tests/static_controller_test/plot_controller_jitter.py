import pandas as pd
import matplotlib.pyplot as plt

# === Load CSV ===
file_path = "static_controller_jitter_test.csv"  # change path if needed
df = pd.read_csv(file_path)

# === Adjust elapsed time to start from zero ===
df["elapsed_time"] = df["elapsed time"] - df["elapsed time"].iloc[0]

# === Define translation and rotation topics explicitly ===
translation_axes = [
    "/metrics/tf_tool0.x",
    "/metrics/tf_tool0.y",
    "/metrics/tf_tool0.z"
]
rotation_axes = [
    "/metrics/tf_tool0.roll",
    "/metrics/tf_tool0.pitch",
    "/metrics/tf_tool0.yaw"
]

# === Combine in desired visual order: left = translation, right = rotation ===
ordered_topics = [
    (translation_axes[0], rotation_axes[0]),
    (translation_axes[1], rotation_axes[1]),
    (translation_axes[2], rotation_axes[2])
]

# === Use Tableau (tab10) colors ===
colors = plt.get_cmap("tab10").colors

# === Create 3×2 subplot layout ===
fig, axes = plt.subplots(3, 2, figsize=(12, 8))

# === Plot translation and rotation pairs row by row ===
for i, (trans_topic, rot_topic) in enumerate(ordered_topics):
    # Left column: translation
    trans_df = df[df["topic"] == trans_topic]
    std_dev_t = trans_df["value"].std()
    axes[i, 0].plot(trans_df["elapsed_time"], trans_df["value"], color=colors[i])
    axes[i, 0].set_title(trans_topic.replace("/metrics/", ""), fontsize=10)
    axes[i, 0].set_xlabel("Elapsed Time (s)")
    axes[i, 0].set_ylabel("Axis Value (m)")
    axes[i, 0].grid(True)
    axes[i, 0].text(
        0.02, 0.95, f"σ = {std_dev_t:.6f}",
        transform=axes[i, 0].transAxes, fontsize=9,
        verticalalignment="top", bbox=dict(facecolor="white", alpha=0.7)
    )

    # Right column: rotation
    rot_df = df[df["topic"] == rot_topic]
    std_dev_r = rot_df["value"].std()
    axes[i, 1].plot(rot_df["elapsed_time"], rot_df["value"], color=colors[i + 3])
    axes[i, 1].set_title(rot_topic.replace("/metrics/", ""), fontsize=10)
    axes[i, 1].set_xlabel("Elapsed Time (s)")
    axes[i, 1].set_ylabel("Axis Value (°)")
    axes[i, 1].grid(True)
    axes[i, 1].text(
        0.02, 0.95, f"σ = {std_dev_r:.6f}",
        transform=axes[i, 1].transAxes, fontsize=9,
        verticalalignment="top", bbox=dict(facecolor="white", alpha=0.7)
    )

# === Global layout and save ===
# fig.suptitle("Static Teleoperation Stability Test", fontsize=14, fontweight="bold")
fig.tight_layout(rect=[0, 0, 1, 0.96])

plt.savefig("teleop_static_stability.png", dpi=300)
plt.savefig("teleop_static_stability.pdf")
plt.show()

