import os
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

# Root directory (current folder)
root_dir = "."

# Motion keywords and display names
motion_labels = {
    "up": "Upwards",
    "down": "Downwards",
    "l2r": "Left-to-Right",
    "r2l": "Right-to-Left",
}

def fit_3d_line_and_msre(x, y, z):
    """Fit a 3D line using least squares and return Mean Squared Residual Error (MSRE)."""
    data = np.vstack((x, y, z)).T
    centroid = np.mean(data, axis=0)
    data_centered = data - centroid
    _, _, vh = np.linalg.svd(data_centered)
    direction = vh[0]
    projection = (data_centered @ direction[:, np.newaxis]) * direction[np.newaxis, :]
    residuals = data_centered - projection
    return np.mean(np.sum(residuals**2, axis=1))

# Collect CSV files
csv_files = []
for dirpath, _, filenames in os.walk(root_dir):
    for file in filenames:
        if file.endswith(".csv"):
            csv_files.append(os.path.join(dirpath, file))

print(f"Found {len(csv_files)} CSV files.")

# Store per-motion results
results = {motion: [] for motion in motion_labels.keys()}

for csv_file in csv_files:
    motion = None
    filename_lower = os.path.basename(csv_file).lower()
    for key in motion_labels.keys():
        if key in filename_lower:
            motion = key
            break
    if motion is None:
        continue  # skip unrelated files

    try:
        df = pd.read_csv(csv_file)
        time_col = next((c for c in df.columns if "time" in c.lower()), None)
        if time_col is None or "topic" not in df.columns:
            continue

        pivot_df = df.pivot(index=time_col, columns="topic", values=df.columns[-1])
        possible_xyz = [c for c in pivot_df.columns if any(a in c.lower() for a in ["x", "y", "z"])]
        if len(possible_xyz) < 3:
            continue

        x_col = next(c for c in possible_xyz if "x" in c.lower())
        y_col = next(c for c in possible_xyz if "y" in c.lower())
        z_col = next(c for c in possible_xyz if "z" in c.lower())

        x = pivot_df[x_col].dropna().values
        y = pivot_df[y_col].dropna().values
        z = pivot_df[z_col].dropna().values

        stds = [np.std(x), np.std(y), np.std(z)]
        deltas = [x[-1] - x[0], y[-1] - y[0], z[-1] - z[0]]  # keep directional delta

        results[motion].append({"std": stds, "delta": deltas})

    except Exception as e:
        print(f"⚠️ Failed to process {csv_file}: {e}")

# ======================
# Generate charts per motion
# ======================
for motion, entries in results.items():
    if not entries:
        print(f"⚠️ No data for motion '{motion}', skipping.")
        continue

    # Stack arrays and compute means
    stds_all = np.array([e["std"] for e in entries])
    deltas_all = np.array([e["delta"] for e in entries])
    mean_stds = np.mean(stds_all, axis=0)
    mean_deltas = np.mean(deltas_all, axis=0)

    axes_labels = ["X", "Y", "Z"]
    x_positions = np.arange(len(axes_labels))
    bar_width = 0.35

    fig, ax = plt.subplots(figsize=(7, 5))
    std_bars = ax.bar(x_positions - bar_width/2, mean_stds, bar_width, label="Mean Std Dev (σ)")
    delta_bars = ax.bar(x_positions + bar_width/2, mean_deltas, bar_width, label="Mean Delta (Δ)")

    # Add numeric labels above each bar
    def add_labels(bars):
        for bar in bars:
            height = bar.get_height()
            ax.text(
                bar.get_x() + bar.get_width()/2,
                height + np.sign(height)*0.003,  # offset slightly above/below for negative values
                f"{height:.4f}",
                ha='center', va='bottom' if height >= 0 else 'top',
                fontsize=8, color='black'
            )

    add_labels(std_bars)
    add_labels(delta_bars)

    ax.set_xticks(x_positions)
    ax.set_xticklabels(axes_labels)
    ax.set_ylabel("Value")
    ax.set_title(f"{motion_labels[motion]} — Mean Axis Statistics")
    ax.legend()
    ax.grid(True, axis="y", linestyle="--", alpha=0.6)
    plt.tight_layout()

    output_path = f"motion_{motion}_summary.png"
    plt.savefig(output_path)
    plt.close()
    print(f"✅ Saved summary chart for motion '{motion_labels[motion]}' → {output_path}")

