import os
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

# Root directory (current folder)
root_dir = "."

# Motion mapping
motion_to_group = {
    "up": "Vertical",
    "down": "Vertical",
    "l2r": "Horizontal",
    "r2l": "Horizontal",
}

def fit_3d_line_and_msre(x, y, z):
    """Fit a 3D line using least squares and return Mean Squared Residual Error (MSRE)."""
    data = np.vstack((x, y, z)).T
    centroid = np.mean(data, axis=0)
    data_centered = data - centroid
    _, _, vh = np.linalg.svd(data_centered)
    direction = vh[0]  # principal direction vector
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

# Store MSREs grouped by Vertical/Horizontal
results = {"Vertical": [], "Horizontal": []}

for csv_file in csv_files:
    group = None
    filename_lower = os.path.basename(csv_file).lower()
    for key, category in motion_to_group.items():
        if key in filename_lower:
            group = category
            break
    if group is None:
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

        msre = fit_3d_line_and_msre(x, y, z)
        results[group].append(msre)

    except Exception as e:
        print(f"⚠️ Failed to process {csv_file}: {e}")

# ======================
# Create summary chart
# ======================
groups = []
mean_msres = []

for group, values in results.items():
    if values:
        groups.append(group)
        mean_msres.append(np.mean(values))
    else:
        print(f"⚠️ No MSRE data for '{group}', skipping.")

if not mean_msres:
    print("❌ No MSRE data available to plot.")
else:
    fig, ax = plt.subplots(figsize=(6, 4))
    colors = ["#4a90e2", "#f5a623"]
    bars = ax.bar(groups, mean_msres, color=colors)

    ax.set_ylabel("Average MSRE")
    ax.set_title("Average 3D Line Fit MSRE — Vertical vs Horizontal Motion")
    ax.grid(True, axis="y", linestyle="--", alpha=0.6)

    # Add numeric labels on bars
    for bar in bars:
        height = bar.get_height()
        ax.text(
            bar.get_x() + bar.get_width() / 2,
            height,
            f"{height:.6f}",
            ha="center",
            va="bottom",
            fontsize=9,
            color="black",
        )

    plt.tight_layout()
    output_path = "motion_axis_msre_summary.png"
    plt.savefig(output_path)
    plt.close()
    print(f"✅ Saved axis-level MSRE summary chart → {output_path}")

