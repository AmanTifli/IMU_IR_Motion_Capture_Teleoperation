import os
import pandas as pd
import matplotlib.pyplot as plt

# Root directory (current folder)
root_dir = "."

# Collect all CSV files recursively
csv_files = []
for dirpath, _, filenames in os.walk(root_dir):
    for file in filenames:
        if file.endswith(".csv"):
            csv_files.append(os.path.join(dirpath, file))

print(f"Found {len(csv_files)} CSV files.")

# Iterate over each CSV file
for csv_file in csv_files:
    try:
        df = pd.read_csv(csv_file)
        
        # Try to find time column
        time_col = None
        for col in df.columns:
            if 'time' in col.lower():
                time_col = col
                break
        
        if time_col is None:
            print(f"⚠️ No time column found in {csv_file}, skipping.")
            continue

        # Expect columns like ['elapsed_time', 'topic', 'value']
        if 'topic' not in df.columns:
            print(f"⚠️ No 'topic' column found in {csv_file}, skipping.")
            continue

        # Plot X, Y, Z data
        fig, ax = plt.subplots(figsize=(8, 5))
        for axis_name, group in df.groupby('topic'):
            ax.plot(group[time_col], group[group.columns[-1]], label=axis_name)
        
        ax.set_title(f"End-Effector Axes vs Time\n{os.path.basename(csv_file)}")
        ax.set_xlabel("Elapsed Time (s)")
        ax.set_ylabel("Axis Value")
        ax.legend()
        ax.grid(True)
        plt.tight_layout()

        # Save figure next to CSV file
        output_path = os.path.splitext(csv_file)[0] + "_plot.png"
        plt.savefig(output_path)
        plt.close()
        print(f"✅ Saved plot to {output_path}")

    except Exception as e:
        print(f"❌ Failed to process {csv_file}: {e}")

