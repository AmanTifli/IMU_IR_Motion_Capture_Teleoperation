import pandas as pd
import matplotlib.pyplot as plt
from pathlib import Path

# === Search for all CSV files recursively ===
base_dir = Path(".")  # change this if needed
csv_files = list(base_dir.rglob("*.csv"))

print(f"Found {len(csv_files)} CSV files.\n")

# === Store previous labels to allow reuse ===
last_x_label = None
last_y_label = None

for filename in csv_files:
    print("==================================================================================")
    print(f"Processing: {filename}")

    try:
        df = pd.read_csv(filename)

        # === Basic validation ===
        required_cols = {"x value", "value", "topic"}
        if not required_cols.issubset(df.columns):
            print(f"⚠️ Skipping {filename} (missing columns)")
            continue

        # === Get unique topics and pair *_raw with *_comp ===
        topics = df["topic"].unique()
        paired_topics = {}

        for t in topics:
            if t.endswith("_raw"):
                base = t[:-4]  # remove '_raw'
                comp_name = base + "_comp"
                if comp_name in topics:
                    paired_topics[base] = (t, comp_name)

        if not paired_topics:
            print(f"⚠️ No raw/comp pairs found in {filename}")
            continue

        # === Ask user whether to reuse previous labels ===
        if last_x_label and last_y_label:
            reuse = input(
                f"\n👉 For file: {filename.name}\nReuse previous axis labels "
                f"(X='{last_x_label}', Y='{last_y_label}')? [Y/n]: "
            ).strip().lower()
        else:
            reuse = "n"

        if reuse == "n":
            x_label = input("Enter label for X-axis (default: 'x value'): ") or "x value"
            y_label = input("Enter label for Y-axis (default: 'value'): ") or "value"
            last_x_label, last_y_label = x_label, y_label
        else:
            x_label, y_label = last_x_label, last_y_label

        # === Plot each pair ===
        plt.figure(figsize=(10, 6))
        for base, (raw, comp) in paired_topics.items():
            df_raw = df[df["topic"] == raw]
            df_comp = df[df["topic"] == comp]

            plt.plot(df_raw["x value"], df_raw["value"], color='orange', label=f"{base} raw")
            plt.plot(df_comp["x value"], df_comp["value"], color='blue', label=f"{base} comp")

        plt.xlabel(x_label)
        plt.ylabel(y_label)
        plt.title(f"{filename.stem}: Raw (red) vs Comp (blue)")
        plt.legend()
        plt.grid(True)
        plt.tight_layout()

        # === Save plot next to CSV file ===
        output_path = filename.with_suffix(".png")
        plt.savefig(output_path, dpi=300)
        plt.close()

        print(f"✅ Saved plot: {output_path}\n")

    except Exception as e:
        print(f"❌ Error processing {filename}: {e}\n")

print("🎉 All done!")
