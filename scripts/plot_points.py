import matplotlib.pyplot as plt

# Example data
x = [164.7014, 138.7816, 197.1056, 126.2653, 213.8908]
y = [105.6533, 139.3855, 135.4640, 187.2832, 181.6826]

# Plot
plt.scatter(x, y)
plt.xlabel("X values")
plt.ylabel("Y values")
plt.title("Scatter Plot of Points")
plt.grid(True)
plt.show()

