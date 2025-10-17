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
        # Combined Figure (Line + Bar)
        # =======================
        fig, (ax_line, ax_bar) = plt.subplots(1, 2, figsize=(14, 5))
        fig.suptitle(f"End-Effector Analysis — {os.path.basename(csv_file)}", fontsize=12, fontweight='bold')

        # ---- Line Chart ----
        for axis_name, group in df.groupby('topic'):
            ax_line.plot(group[time_col], group[group.columns[-1]], label=axis_name)

        ax_line.set_title("Axes vs Time")
        ax_line.set_xlabel("Elapsed Time (s)")
        ax_line.set_ylabel("Axis Value")
        ax_line.legend()
        ax_line.grid(True)

        # Display metrics on line chart
        metrics_text = ""
        if msre is not None:
            metrics_text += f"3D Line Fit MSRE = {msre:.6f}\n"
        if std_devs is not None and deltas is not None:
            metrics_text += (
                f"σx = {std_devs['X']:.6f}, σy = {std_devs['Y']:.6f}, σz = {std_devs['Z']:.6f}\n"
                f"Δx = {deltas['X']:.6f}, Δy = {deltas['Y']:.6f}, Δz = {deltas['Z']:.6f}"
            )

        if metrics_text:
            ax_line.text(
                0.02, 0.95, metrics_text,
                transform=ax_line.transAxes,
                fontsize=9,
                color='red',
                verticalalignment='top',
                bbox=dict(facecolor='white', alpha=0.7, edgecolor='none')
            )

        # ---- Bar Chart ----
        if std_devs is not None and deltas is not None:
            axes_labels = ['X', 'Y', 'Z']
            std_values = [std_devs[a] for a in axes_labels]
            delta_values = [deltas[a] for a in axes_labels]

            x_positions = np.arange(len(axes_labels))
            bar_width = 0.35

            ax_bar.bar(x_positions - bar_width/2, std_values, bar_width, label='Std Dev (σ)')
            ax_bar.bar(x_positions + bar_width/2, delta_values, bar_width, label='Delta (Δ)')

            ax_bar.set_xticks(x_positions)
            ax_bar.set_xticklabels(axes_labels)
            ax_bar.set_ylabel("Value")
            ax_bar.set_title("Axis Statistics (σ & Δ)")
            ax_bar.legend()
            ax_bar.grid(True, axis='y', linestyle='--', alpha=0.6)

        plt.tight_layout(rect=[0, 0, 1, 0.96])

        output_path = os.path.splitext(csv_file)[0] + "_combined.png"
        plt.savefig(output_path)
        plt.close()
        print(f"✅ Saved combined chart to {output_path}")

    except Exception as e:
        print(f"❌ Failed to process {csv_file}: {e}")

