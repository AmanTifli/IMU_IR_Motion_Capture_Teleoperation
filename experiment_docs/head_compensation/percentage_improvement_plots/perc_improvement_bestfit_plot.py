import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
from pathlib import Path
from statistics import mean, mode, StatisticsError

# === Search recursively for CSV files ===
base_dir = Path(".")
csv_files = list(base_dir.rglob("*.csv"))

print(f"Found {len(csv_files)} CSV files.\n")

last_x_label = None
current_folder = None

for filename in csv_files:
    try:
        df = pd.read_csv(filename)
        if not {"x value", "%-improvement"}.issubset(df.columns):
            print(f"⚠️ Skipping {filename.name} (missing 'x value' or '%-improvement')")
            continue

        # Print a header when entering a new folder
        folder_name = filename.parent.name
        if folder_name != current_folder:
            current_folder = folder_name
            print("========================================================================")
            print(f"📂 Now processing folder: {folder_name}\n")

        # Ask for X-axis label (reuse option)
        if last_x_label:
            reuse = input(
                f"\nReuse previous X-axis label ('{last_x_label}') for folder '{folder_name}'? [Y/n]: "
            ).strip().lower()
        else:
            reuse = "n"

        if reuse == "n":
            x_label = input(
                f"Enter label for X-axis for '{filename.name}' in folder '{folder_name}' (default: 'x value'): "
            ) or "x value"
            last_x_label = x_label
        else:
            x_label = last_x_label

        x = df["x value"]
        y = df["%-improvement"]

        # === Compute mean ===
        mean_val = np.mean(y)

        # === Fit a polynomial best-fit line (degree 3) ===
        coeffs = np.polyfit(x, y, 3)
        poly_eq = np.poly1d(coeffs)
        y_fit = poly_eq(x)

        # === Plot ===
        plt.figure(figsize=(10, 6))

        # Blue line (normal data)
        plt.plot(x, y, color="blue", label="Data", linewidth=1.5, alpha=0.8)
        plt.scatter(x, y, color="blue", s=20, alpha=0.6)

        # Red best-fit curve
        plt.plot(x, y_fit, color="red", label="Best-fit (3rd order)", linewidth=2)

        # Labels and grid
        plt.xlabel(x_label)
        plt.ylabel("Percentage Compensation (%)")
        plt.legend()
        plt.grid(True)
        plt.tight_layout()

        # === Display mean ===
        text_box = (
            f"Mean: {mean_val:.2f}%"
        )
        plt.text(
            0.02, 0.95, text_box,
            transform=plt.gca().transAxes,
            fontsize=10,
            verticalalignment="top",
            bbox=dict(facecolor="white", alpha=0.7, edgecolor="none", pad=5)
        )

        # === Save output ===
        output_path = filename.with_suffix(".png")
        plt.savefig(output_path, dpi=300)
        plt.close()

        print(f"✅ Saved plot: {output_path}")

    except Exception as e:
        print(f"❌ Error processing {filename}: {e}")

print("\n🎉 All plots generated!")
