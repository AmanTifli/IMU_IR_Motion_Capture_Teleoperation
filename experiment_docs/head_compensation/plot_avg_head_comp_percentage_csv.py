import pandas as pd
import matplotlib.pyplot as plt
from pathlib import Path
from collections import defaultdict

# === Base directory ===
base_dir = Path(".")  # change if needed
all_csv_files = list(base_dir.rglob("*.csv"))

print(f"Found {len(all_csv_files)} CSV files.\n")

# === Group CSVs by parent folder ===
folders = defaultdict(list)
for f in all_csv_files:
    folders[f.parent].append(f)

# === Stability parameters ===
eps = 1e-6        # Prevents division by zero when raw ≈ 0
min_denom = 1e-3  # Filters out very small raw+comp values

# === Store last x_label for reuse ===
last_x_label = None

for folder, csv_files in folders.items():
    print("========================================================================")
    print(f"\n📂 Processing folder: {folder} ({len(csv_files)} files)")

    all_results = []

    for filename in csv_files:
        try:
            df = pd.read_csv(filename)
            if not {"x value", "value", "topic"}.issubset(df.columns):
                print(f"⚠️ Skipping {filename.name}: missing columns")
                continue

            # Identify *_raw and *_comp pairs
            topics = df["topic"].unique()
            paired_topics = {}
            for t in topics:
                if t.endswith("_raw"):
                    base = t[:-4]
                    comp_name = base + "_comp"
                    if comp_name in topics:
                        paired_topics[base] = (t, comp_name)

            if not paired_topics:
                print(f"⚠️ No raw/comp pairs in {filename.name}")
                continue

            for base, (raw, comp) in paired_topics.items():
                df_raw = df[df["topic"] == raw].sort_values("x value")
                df_comp = df[df["topic"] == comp].sort_values("x value")

                # Merge raw and comp on the same x values
                merged = pd.merge(df_raw, df_comp, on="x value", suffixes=("_raw", "_comp"))
                if merged.empty:
                    continue

                # Filter out very small denominators
                denom = merged["value_raw"].abs() + merged["value_comp"].abs()
                merged = merged[denom > min_denom].copy()

                if merged.empty:
                    print(f"⚠️ Skipping {base}: all denominators too small")
                    continue

                # === Percentage improvement formula (with epsilon) ===
                merged["%-improvement"] = (
                    (merged["value_raw"] - merged["value_comp"]) /
                    (merged["value_raw"] + eps)
                ) * 100

                all_results.append(merged[["x value", "%-improvement"]])

        except Exception as e:
            print(f"❌ Error processing {filename.name}: {e}")

    # === Skip empty folders ===
    if not all_results:
        print(f"⚠️ No valid data in folder {folder}")
        continue

    # === Combine results by averaging across all files ===
    combined = pd.concat(all_results, ignore_index=True)
    mean_data = combined.groupby("x value", as_index=False).mean()

    # === Ask for x-axis label ===
    if last_x_label:
        reuse = input(
            f"\nReuse previous X-axis label ('{last_x_label}')? [Y/n]: "
        ).strip().lower()
    else:
        reuse = "n"

    if reuse == "n":
        x_label = input(f"Enter label for X-axis for folder '{folder.name}' (default: 'x value'): ") or "x value"
        last_x_label = x_label
    else:
        x_label = last_x_label

    # === Plot ===
    plt.figure(figsize=(10, 6))
    plt.plot(mean_data["x value"], mean_data["%-improvement"], label=f"{folder.name} avg", color="blue")
    plt.xlabel(x_label)
    plt.ylabel("%-improvement")
    plt.legend()
    plt.grid(True)
    plt.tight_layout()

    # === Save ===
    output_path = folder / f"perc_improvement_avg_{folder.name}.png"
    plt.savefig(output_path, dpi=300)
    plt.close()

    print(f"✅ Saved folder average plot: {output_path}")

print("\n🎉 All done!")

