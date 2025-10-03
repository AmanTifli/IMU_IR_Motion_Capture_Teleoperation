import pandas as pd
import plotly.graph_objects as go

file_path = "painting_line_down_1.csv"
df = pd.read_csv(file_path)

# Filter only x, y, z topics
coords = df[df["topic"].str.contains("tf_tool0")]

# Pivot with aggregation to handle duplicates
pivoted = coords.pivot_table(
    index="elapsed time",
    columns="topic",
    values="value",
    aggfunc="mean"
).rename(columns={
    "/metrics/tf_tool0.x": "x",
    "/metrics/tf_tool0.y": "y",
    "/metrics/tf_tool0.z": "z"
}).dropna()

# Make interactive 3D plot
fig = go.Figure(data=[go.Scatter3d(
    x=pivoted["x"],
    y=pivoted["y"],
    z=pivoted["z"],
    mode="lines+markers",
    marker=dict(size=3, color=pivoted.index, colorscale="Viridis", showscale=True),
    line=dict(width=3, color="blue"),
    name="Tool Path"
)])

fig.update_layout(
    scene=dict(
        xaxis_title="X",
        yaxis_title="Y",
        zaxis_title="Z"
    ),
    title="3D Interactive Tool Trajectory (colored by time)",
    width=800,
    height=700
)

fig.show()

