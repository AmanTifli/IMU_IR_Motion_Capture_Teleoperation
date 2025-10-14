import pandas as pd
import matplotlib.pyplot as plt
from pathlib import Path

# === Search for all CSV files recursively ===
base_dir = Path(".")  # change this if needed
csv_files = list(base_dir.rglob("*.csv"))

print(f"Found {len(csv_files)} CSV files.\n")

# === Store previous X label to allow reuse ===
last_x_label = None

for filename in csv_files:
    print(f"Processing: {filename}")

    try:
        df = pd.read_csv(filename)

        # === Basic validation ===
        required_cols = {"x value", "value", "topic"}
        if not required_cols.issubset(df.columns):
            print(f"⚠️ Skipping {filename} (missing columns)")
            continue

        # === Identify *_raw and *_comp pairs ===
        topics = df["topic"].unique()
        paired_topics = {}

        for t in topics:
            if t.endswith("_raw"):
                base = t[:-4]
                comp_name = base + "_comp"
                if comp_name in topics:
                    paired_topics[base] = (t, comp_name)

        if not paired_topics:
            print(f"⚠️ No raw/comp pairs found in {filename}")
            continue

        # === Ask user whether to reuse previous X-axis label ===
        if last_x_label:
            reuse = input(
                f"\n👉 For file: {filename.name}\nReuse previous X-axis label "
                f"('{last_x_label}')? [Y/n]: "
            ).strip().lower()
        else:
            reuse = "n"

        if reuse == "n":
            x_label = input("Enter label for X-axis (default: 'x value'): ") or "x value"
            last_x_label = x_label
        else:
            x_label = last_x_label

        # === Plot percentage compensation for each pair ===
        plt.figure(figsize=(10, 6))

        for base, (raw, comp) in paired_topics.items():
            df_raw = df[df["topic"] == raw].sort_values("x value")
            df_comp = df[df["topic"] == comp].sort_values("x value")

            # Merge raw and comp on the same x values
            merged = pd.merge(df_raw, df_comp, on="x value", suffixes=("_raw", "_comp"))
            if merged.empty:
                print(f"⚠️ Skipping {base}: mismatched x-values")
                continue

            # === Stable percentage compensation calculation ===
            eps = 1e-6  # to prevent division blow-up when denom is tiny
            denom = merged["value_raw"].abs() + merged["value_comp"].abs()

            # Filter out unreliable points (denominator too small)
            merged = merged[denom > 1e-3].copy()

            if merged.empty:
                print(f"⚠️ Skipping {base}: all denominators too small")
                continue

            merged["%-compensation"] = (
                merged["value_comp"] / (merged["value_raw"] + merged["value_comp"] + eps)
            ) * 100

            plt.plot(
                merged["x value"],
                merged["%-compensation"],
                label=f"{base} %-compensation"
            )

        plt.xlabel(x_label)
        plt.ylabel("%-compensation")
        plt.title(f"{filename.stem}: %-compensation (comp / (raw + comp) * 100)")
        plt.legend()
        plt.grid(True)
        plt.tight_layout()

        # === Save plot as perc_compensation_{original}.png ===
        output_path = filename.with_name(f"perc_compensation_{filename.stem}.png")
        plt.savefig(output_path, dpi=300)
        plt.close()

        print(f"✅ Saved plot: {output_path}\n")

    except Exception as e:
        print(f"❌ Error processing {filename}: {e}\n")

print("🎉 All done!")
