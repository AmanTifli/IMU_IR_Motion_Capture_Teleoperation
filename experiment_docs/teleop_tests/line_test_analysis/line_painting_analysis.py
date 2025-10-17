import os
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

# Root directory (current folder)
root_dir = "."

# Collect all CSV files recursively
csv_files = []
for dirpath, _, filenames in os.walk(root_dir):
    for file in filenames:
        if file.endswith(".csv"):
            csv_files.append(os.path.join(dirpath, file))

print(f"Found {len(csv_files)} CSV files.")

def fit_line_3d(points):
    """
    Fits a 3D line to a set of points using least squares.
    Returns: point_on_line, direction_vector, msre
    """
    centroid = points.mean(axis=0)
    uu, dd, vv = np.linalg.svd(points - centroid)
    direction = vv[0]
    projected = centroid + np.outer((points - centroid) @ direction, direction)
    residuals = np.linalg.norm(points - projected, axis=1)
    msre = np.mean(residuals ** 2)
    return centroid, direction, msre

# Iterate over each CSV file
for csv_file in csv_files:
    try:
        df = pd.read_csv(csv_file)
        
        # Find time column
        time_col = next((col for col in df.columns if 'time' in col.lower()), None)
        if time_col is None:
            print(f"⚠️ No time column found in {csv_file}, skipping.")
            continue

        if 'topic' not in df.columns:
            print(f"⚠️ No 'topic' column found in {csv_file}, skipping.")
            continue

        # Extract 3D points (X, Y, Z)
        axes = ['x', 'y', 'z']
        topic_groups = {axis: df[df['topic'].str.contains(axis, case=False)] for axis in axes}
        if not all(topic_groups[axis].shape[0] > 0 for axis in axes):
            print(f"⚠️ Missing one or more axes in {csv_file}, skipping 3D fit.")
            continue

        # Align by time (assume same length or interpolate)
        time_vals = sorted(set.intersection(*[set(g[time_col]) for g in topic_groups.values()]))
        xyz = np.column_stack([
            topic_groups[axis].set_index(time_col).reindex(time_vals).iloc[:, -1].values
            for axis in axes
        ])

        # Fit 3D line
        centroid, direction, msre = fit_line_3d(xyz)
        print(f"✅ {os.path.basename(csv_file)} — MSRE: {msre:.6f}")

        # Plot 3D data + line
        fig = plt.figure(figsize=(8, 6))
        ax = fig.add_subplot(111, projection='3d')
        ax.plot(xyz[:, 0], xyz[:, 1], xyz[:, 2], 'o', label='Data', alpha=0.6)

        # Plot fitted line
        t = np.linspace(-0.5, 0.5, 100)
        line_points = centroid + t[:, np.newaxis] * direction
        ax.plot(line_points[:, 0], line_points[:, 1], line_points[:, 2], 'r-', label='Fitted line')

        ax.set_title(f"3D Line Fit — {os.path.basename(csv_file)}\nMSRE = {msre:.6f}")
        ax.set_xlabel('X')
        ax.set_ylabel('Y')
        ax.set_zlabel('Z')
        ax.legend()
        plt.tight_layout()

        # Save figure
        output_path = os.path.splitext(csv_file)[0] + "_3Dfit.png"
        plt.savefig(output_path)
        plt.close()

    except Exception as e:
        print(f"❌ Failed to process {csv_file}: {e}")

