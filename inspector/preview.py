"""Browser previews use measured points and actual CAD triangles, in millimetres."""
import numpy as np
import plotly.graph_objects as go


def mesh_arrays(mesh, limit=30000):
    display = mesh.simplify_quadric_decimation(limit) if len(mesh.triangles) > limit else mesh
    return {"vertices": np.asarray(display.vertices).copy(),
            "triangles": np.asarray(display.triangles).copy(),
            "original_triangles": len(mesh.triangles)}


def mesh_trace(arrays, name="CAD surface", opacity=.65):
    vertices, triangles = arrays["vertices"], arrays["triangles"]
    return go.Mesh3d(x=vertices[:, 0], y=vertices[:, 1], z=vertices[:, 2],
        i=triangles[:, 0], j=triangles[:, 1], k=triangles[:, 2],
        name=name, color="#e4b676", opacity=opacity, flatshading=False,
        lighting=dict(ambient=.5, diffuse=.8, specular=.3),
        hovertemplate="CAD X %{x:.3f}<br>Y %{y:.3f}<br>Z %{z:.3f} mm<extra></extra>")


def geometry_figure(points=None, surface=None, reference_points=None):
    fig = go.Figure()
    if surface is not None:
        fig.add_trace(mesh_trace(surface, opacity=.45 if points is not None else 1.0))
    for array, name, color in [(reference_points, "Reference points", "#e4b676"),
                                (points, "Measured cloud", "#65d7e8")]:
        if array is None:
            continue
        array = np.asarray(array)
        if len(array) > 20000:
            array = array[np.random.default_rng(42).choice(len(array), 20000, replace=False)]
        fig.add_trace(go.Scatter3d(x=array[:, 0], y=array[:, 1], z=array[:, 2],
            mode="markers", name=name, marker=dict(size=1.8, color=color, opacity=.8),
            hovertemplate="X %{x:.3f}<br>Y %{y:.3f}<br>Z %{z:.3f} mm<extra></extra>"))
    fig.update_layout(template="plotly_dark", height=410, margin=dict(l=0, r=0, t=10, b=0),
        scene=dict(aspectmode="data", xaxis_title="X (mm)", yaxis_title="Y (mm)", zaxis_title="Z (mm)"),
        legend=dict(orientation="h"), uirevision="input-geometry")
    return fig
