import html
import json
import numpy as np
import plotly.graph_objects as go


def deviation_figure(aligned, reference, distances, tolerance, reference_mesh=None):
    points, cad = np.asarray(aligned.points), np.asarray(reference.points)
    rng = np.random.default_rng(42)
    a = rng.choice(len(points), min(15000, len(points)), replace=False)
    b = rng.choice(len(cad), min(10000, len(cad)), replace=False)
    fig = go.Figure()
    if reference_mesh is not None:
        from .preview import mesh_arrays, mesh_trace
        fig.add_trace(mesh_trace(mesh_arrays(reference_mesh), opacity=.25))
    else:
        fig.add_trace(go.Scatter3d(x=cad[b, 0], y=cad[b, 1], z=cad[b, 2], mode="markers", name="Reference points",
                                  marker=dict(size=1.5, color="#8b9eac", opacity=.15), hoverinfo="skip"))
    fig.add_trace(go.Scatter3d(x=points[a, 0], y=points[a, 1], z=points[a, 2], mode="markers", name="Measured scan",
        customdata=distances[a], marker=dict(size=2, color=distances[a], cmin=0, cmax=tolerance * 3,
        colorscale=[[0, "#56d3a2"], [1/3, "#f0d469"], [1, "#ff7068"]], colorbar=dict(title="Distance (mm)")),
        hovertemplate="Distance %{customdata:.4f} mm<extra>Measured scan</extra>"))
    fig.update_layout(template="plotly_dark", height=600, margin=dict(l=0, r=0, t=20, b=0),
                      scene=dict(aspectmode="data", xaxis_title="X (mm)", yaxis_title="Y (mm)", zaxis_title="Z (mm)"),
                      legend=dict(orientation="h"))
    return fig


def write_html_report(path, report, aligned, reference, distances, reference_mesh=None):
    figure = deviation_figure(aligned, reference, distances, report["tolerance_mm"], reference_mesh).to_html(full_html=False, include_plotlyjs=True)
    metrics = report["scan_to_reference_surface"]
    reliable = report.get("coverage_reliable", report["assessment"] != "ALIGNMENT_REVIEW_REQUIRED")
    coverage_label = f"{report['reference_coverage_fraction']:.1%}" if reliable else "Unavailable (alignment failed)"
    notes = "".join(f"<li>{html.escape(note)}</li>" for note in report["warnings"])
    body = f'''<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>CAD / Cloud Comparison Report</title><style>body{{background:#0c141e;color:#e3edf3;font:15px system-ui;max-width:1200px;margin:40px auto;padding:0 24px}}h1{{font-size:32px}}.cards{{display:flex;gap:20px;flex-wrap:wrap}}.cards>div{{padding:20px;background:#172532;border-radius:12px;min-width:170px}}strong{{font-size:25px}}li{{margin-bottom:10px}}details{{margin-top:30px}}pre{{white-space:pre-wrap;overflow-wrap:anywhere}}</style>
<p>GEOMETRIC INSPECTION PROTOTYPE</p><h1>{html.escape(report['assessment'].replace('_',' ').title())}</h1>
<div class="cards"><div>Observed RMS<br><strong>{metrics['rms_mm']:.4f} mm</strong></div><div>Observed P95<br><strong>{metrics['p95_mm']:.4f} mm</strong></div><div>Outside tolerance<br><strong>{metrics['outside_tolerance_fraction']:.1%}</strong></div><div>Reference coverage<br><strong>{coverage_label}</strong></div></div>
<p>Tolerance: {report['tolerance_mm']} mm · Coverage radius: {report['coverage_radius_mm']} mm · Route: {html.escape(report['route'])}</p>
{figure}<h2>Interpretation</h2><ul>{notes}</ul><details><summary>Full machine-readable report</summary><pre>{html.escape(json.dumps(report,indent=2))}</pre></details></html>'''
    path.write_text(body, encoding="utf-8")
