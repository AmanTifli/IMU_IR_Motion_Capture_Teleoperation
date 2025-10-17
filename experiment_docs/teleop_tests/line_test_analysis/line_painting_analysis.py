import os
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

# Root directory (current folder)
root_dir = "."

def fit_3d_line_and_msre(x, y, z):
    """Fit a 3D line using least squares and return Mean Squared Residual Error (MSRE)."""
    data = np.vstack((x, y, z)).T
    centroid = np.mean(data, axis=0)
    data_centered = data - centroid
    _, _, vh = np.linalg.svd(data_centered)
    direction = vh[0]  # principal direction vector
    projection = (data_centered @ direction[:, np.newaxis]) * direction[np.newaxis, :]
    residuals = data_centered - projection
    msre = np.mean(np.sum(residuals**2, axis=1))
    return msre

# Collect all CSV files recursively
csv_files = []
for dirpath, _, filenames in os.walk(root_dir):
    for file in filenames:
        if file.endswith(".csv"):
            csv_files.append(os.path.join(dirpath, file))

print(f"Found {len(csv_files)} CSV files.")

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

        # Pivot data into columns (X, Y, Z)
        pivot_df = df.pivot(index=time_col, columns='topic', values=df.columns[-1])

        # Attempt to extract X, Y, Z columns
        possible_xyz = [col for col in pivot_df.columns if any(axis in col.lower() for axis in ['x', 'y', 'z'])]
        if len(possible_xyz) < 3:
            print(f"⚠️ Not enough XYZ data in {csv_file}, skipping 3D fit.")
            msre = None
            std_devs = None
            deltas = None
        else:
            x_col = next(col for col in possible_xyz if 'x' in col.lower())
            y_col = next(col for col in possible_xyz if 'y' in col.lower())
            z_col = next(col for col in possible_xyz if 'z' in col.lower())

            x = pivot_df[x_col].dropna().values
            y = pivot_df[y_col].dropna().values
            z = pivot_df[z_col].dropna().values

            msre = fit_3d_line_and_msre(x, y, z)
            std_devs = {'X': np.std(x), 'Y': np.std(y), 'Z': np.std(z)}
            deltas = {'X': x[-1] - x[0], 'Y': y[-1] - y[0], 'Z': z[-1] - z[0]}

        # =======================
        # 1️⃣ Line Chart
        # =======================
        fig, ax = plt.subplots(figsize=(8, 5))
        for axis_name, group in df.groupby('topic'):
            ax.plot(group[time_col], group[group.columns[-1]], label=axis_name)

        ax.set_title(f"End-Effector Axes vs Time\n{os.path.basename(csv_file)}")
        ax.set_xlabel("Elapsed Time (s)")
        ax.set_ylabel("Axis Value")
        ax.legend()
        ax.grid(True)

        # Display metrics on plot
        metrics_text = ""
        if msre is not None:
            metrics_text += f"3D Line Fit MSRE = {msre:.6f}\n"
        if std_devs is not None and deltas is not None:
            metrics_text += (
                f"σx = {std_devs['X']:.6f}, σy = {std_devs['Y']:.6f}, σz = {std_devs['Z']:.6f}\n"
                f"Δx = {deltas['X']:.6f}, Δy = {deltas['Y']:.6f}, Δz = {deltas['Z']:.6f}"
            )

        if metrics_text:
            ax.text(
                0.02, 0.95, metrics_text,
                transform=ax.transAxes,
                fontsize=10,
                color='red',
                verticalalignment='top',
                bbox=dict(facecolor='white', alpha=0.7, edgecolor='none')
            )

        plt.tight_layout()
        output_path = os.path.splitext(csv_file)[0] + "_plot.png"
        plt.savefig(output_path)
        plt.close()
        print(f"✅ Saved line chart to {output_path}")

        # =======================
        # 2️⃣ Bar Chart for Std Dev and Delta
        # =======================
        if std_devs is not None and deltas is not None:
            fig, ax = plt.subplots(figsize=(6, 4))

            axes_labels = ['X', 'Y', 'Z']
            std_values = [std_devs[a] for a in axes_labels]
            delta_values = [deltas[a] for a in axes_labels]

            x_positions = np.arange(len(axes_labels))
            bar_width = 0.35

            ax.bar(x_positions - bar_width/2, std_values, bar_width, label='Std Dev (σ)')
            ax.bar(x_positions + bar_width/2, delta_values, bar_width, label='Delta (Δ)')

            ax.set_xticks(x_positions)
            ax.set_xticklabels(axes_labels)
            ax.set_ylabel("Value")
            ax.set_title(f"Axis Statistics — {os.path.basename(csv_file)}")
            ax.legend()
            ax.grid(True, axis='y', linestyle='--', alpha=0.6)

            plt.tight_layout()
            stats_path = os.path.splitext(csv_file)[0] + "_stats.png"
            plt.savefig(stats_path)
            plt.close()
            print(f"📊 Saved bar chart to {stats_path}")

    except Exception as e:
        print(f"❌ Failed to process {csv_file}: {e}")

