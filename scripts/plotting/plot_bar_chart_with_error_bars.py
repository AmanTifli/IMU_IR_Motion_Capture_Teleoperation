import matplotlib.pyplot as plt
import numpy as np

axes = ['X', 'Y', 'Z', 'Roll', 'Pitch', 'Yaw']
means = [148.20, 79.98, 26.58, 129.68, 122.51, 85.20]  # example data (%)
stds = [6.93, 5.12, 3.48, 12.76, 19.78, 5.27]           # example std deviations (%)

x = np.arange(len(axes))

plt.figure(figsize=(7, 4))
plt.bar(x, means, yerr=stds, capsize=5, alpha=0.8)
plt.axhline(100, color='gray', linestyle='--', linewidth=1)
plt.xticks(x, axes)
plt.ylabel('Mean Δ Accuracy (%)')
plt.ylim(0, max(means) + 20)
plt.grid(axis='y', linestyle='--', alpha=0.5)

plt.title('Pose Delta Accuracy per Axis')
plt.tight_layout()
plt.show()
