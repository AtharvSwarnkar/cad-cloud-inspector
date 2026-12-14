import hashlib
import io
import json
from pathlib import Path
import uuid
import zipfile

import numpy as np
import open3d as o3d
import streamlit as st

from inspector.comparison import compare
from inspector.geometry import (read_cloud, read_mesh, reconstruct, sample_mesh, save_mesh,
                                write_cloud, write_faceted_step)
from inspector.reporting import deviation_figure

ROOT = Path(__file__).resolve().parent
st.set_page_config(page_title="CAD / Cloud Inspector", page_icon="◈", layout="wide")
st.markdown("""<style>.block-container{max-width:1250px;padding-top:2rem}
[data-testid="stMetric"]{background:#152532;border-radius:10px;padding:16px}
.eyebrow{color:#91e5c7;letter-spacing:2px;font-size:12px}</style>
<div class="eyebrow">GEOMETRIC COMPARISON / PROTOTYPE</div>""", unsafe_allow_html=True)
st.title("CAD meets the measured world.")
st.write("Convert a model to points, reconstruct a scan surface, or align and compare a scan with its reference.")
st.caption("All processing runs on this computer. Reports use millimetres. Reconstructed surfaces do not recover the original CAD feature tree.")


def upload_file(upload):
    if upload.size > 100 * 1024 * 1024:
        raise ValueError("Limit uploads to 100 MB; crop or simplify larger files first")
    payload = upload.getvalue()
    directory = ROOT / "uploads" / hashlib.sha256(payload).hexdigest()[:16]
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / ("input" + Path(upload.name).suffix.lower())
    if not path.exists():
        path.write_bytes(payload)
    return path


def new_output():
    path = ROOT / "outputs" / ("ui_" + uuid.uuid4().hex[:12])
    path.mkdir(parents=True, exist_ok=True)
    return path


def show_download(path, label):
    st.download_button(label, path.read_bytes(), file_name=path.name, key=str(path))


comparison_tab, cad_tab, mesh_tab = st.tabs(["Compare scan ↔ reference", "CAD → point cloud", "Point cloud → surface"])

with comparison_tab:
    with st.expander("How to compare", expanded=False):
        st.write("1. Choose a prepared example or upload a matching scan and reference.\n"
                 "2. Set input units, tolerance, alignment and coverage settings.\n"
                 "3. Run comparison and inspect the heatmap, measured deviations and reference coverage.\n"
                 "4. Download the report and CSV/PLY outputs. Unobserved regions are not automatically defects.")
    source = st.radio("Input pair", ["Generated CAD part", "Stanford Bunny scans", "Upload a pair"], horizontal=True)
    scan_path = reference_path = None
    scan_unit = reference_unit = "mm"
    reference_kind = "surface"
    if source == "Generated CAD part":
        scenario = st.selectbox("Scenario", ["Changed surface (+3 mm patch)", "Healthy with noise", "Partial scan / occlusion"])
        filenames = {"Changed surface (+3 mm patch)": "scan_changed.ply", "Healthy with noise": "scan_healthy.ply", "Partial scan / occlusion": "scan_partial.ply"}
        folder = ROOT / "data" / "generated_part"
        scan_path, reference_path = folder / "point_clouds" / filenames[scenario], folder / "cad_models" / "reference.step"
        if not scan_path.exists():
            st.info("Run python make_demo.py to generate the STEP reference and paired scans.")
            scan_path = reference_path = None
        st.caption("Procedural STEP reference and simulated scans. Known noise: 0.03 mm. This example is general geometry, not railway data.")
    elif source == "Stanford Bunny scans":
        folder = ROOT / "data" / "stanford_bunny" / "bunny"
        choices = sorted((folder / "data").glob("*.ply"))
        if choices:
            selected = st.selectbox("Original partial scan", choices, format_func=lambda p: p.name)
            scan_path, reference_path = selected, folder / "reconstruction" / "bun_zipper.ply"
            scan_unit = reference_unit = "m"
            st.caption("Stanford original range scan against its reconstructed mesh. Inputs use metres and need alignment. A raw partial scan cannot establish full-surface conformity.")
        else:
            st.info("Run python download_demo.py to download the Stanford reference mesh and original scans.")
    else:
        a, b = st.columns(2)
        with a:
            scan_upload = st.file_uploader("Measured point cloud", type=["ply", "pcd", "xyz", "txt", "csv", "npy", "npz", "pts"], key="compare_scan")
            scan_unit = st.selectbox("Scan units", ["mm", "m", "cm", "in"])
        with b:
            reference_kind = st.selectbox("Reference type", ["surface", "cloud"], format_func=lambda x: "CAD / triangle surface" if x == "surface" else "Sampled CAD point cloud")
            extensions = ["step", "stp", "iges", "igs", "stl", "obj", "ply", "off", "glb"] if reference_kind == "surface" else ["ply", "pcd", "xyz", "txt", "csv", "npy", "npz"]
            cad_upload = st.file_uploader("Reference CAD or geometry", type=extensions, key="compare_cad")
            reference_unit = st.selectbox("Mesh reference units", ["mm", "m", "cm", "in"])
            st.caption("STEP/IGES use embedded CAD units and are transferred to mm; this selector applies to mesh files.")
        if scan_upload and cad_upload:
            scan_path, reference_path = upload_file(scan_upload), upload_file(cad_upload)
    a, b, c = st.columns(3)
    tolerance = a.number_input("Deviation tolerance (mm)", min_value=.001, value=.5, format="%.3f")
    voxel = b.number_input("Alignment / reconstruction voxel (mm)", min_value=.01, value=1., format="%.2f")
    radius = c.number_input("Reference coverage radius (mm)", min_value=.01, value=2., format="%.2f")
    a, b = st.columns(2)
    alignment_label = a.selectbox("Alignment", ["Automatic global + refinement", "Refine nearby pose (ICP)", "Already aligned — preserve pose"])
    route_label = b.selectbox("Comparison route", ["Scan points to CAD surface (recommended)", "Reconstruct scan surface, then compare"])
    with st.expander("Advanced settings"):
        coverage = st.slider("Required reference coverage (%)", 0, 100, 90) / 100
        allowed = st.slider("Allowed outside-tolerance point fraction (%)", 0., 20., 1., .1) / 100
        mesh_method = st.selectbox("Reconstruction method", ["ball_pivoting", "poisson"])
        tessellation = st.number_input("CAD tessellation deflection (mm)", min_value=.001, value=.05, format="%.3f")
        initial_upload = st.file_uploader("Optional initial scan-mm → CAD-mm transform (4×4 CSV)", type=["csv"], key="initial_transform")
    if st.button("Align and compare", type="primary", disabled=scan_path is None):
        try:
            initial = np.loadtxt(io.BytesIO(initial_upload.getvalue()), delimiter=",") if initial_upload else None
            output = new_output()
            with st.spinner("Aligning geometry and measuring deviations…"):
                report = compare(scan_path, reference_path, output, scan_unit=scan_unit, reference_unit=reference_unit,
                    tolerance_mm=tolerance, voxel_mm=voxel, coverage_radius_mm=radius, min_coverage=coverage,
                    allowed_outlier_fraction=allowed, alignment={"Automatic global + refinement": "global", "Refine nearby pose (ICP)": "icp", "Already aligned — preserve pose": "none"}[alignment_label],
                    route="direct" if route_label.startswith("Scan points") else "reconstructed", reconstruction=mesh_method,
                    initial=initial, tessellation_mm=tessellation, reference_kind=reference_kind)
            st.session_state["last_comparison"] = str(output)
        except Exception as error:
            st.error(f"Comparison could not finish: {error}")
    if "last_comparison" in st.session_state:
        output = Path(st.session_state["last_comparison"])
        report = json.loads((output / "report.json").read_text())
        stats = report["scan_to_reference_surface"]
        st.subheader("Last completed comparison")
        st.info(report["assessment"].replace("_", " ").title())
        a, b, c, d = st.columns(4)
        a.metric("Observed RMS", f"{stats['rms_mm']:.3f} mm")
        b.metric("Observed P95", f"{stats['p95_mm']:.3f} mm")
        c.metric("Outside tolerance", f"{stats['outside_tolerance_fraction']:.1%}")
        d.metric("Reference coverage", f"{report['reference_coverage_fraction']:.1%}")
        scan = o3d.io.read_point_cloud(str(output / "aligned_scan_heatmap.ply"))
        reference = o3d.io.read_point_cloud(str(output / "reference_sampled.ply"))
        distance = np.loadtxt(output / "scan_deviations.csv", delimiter=",", skiprows=1, usecols=3)
        st.plotly_chart(deviation_figure(scan, reference, distance, report["tolerance_mm"]), width="stretch")
        st.caption(f"Report settings: tolerance {report['tolerance_mm']} mm · coverage radius {report['coverage_radius_mm']} mm · route {report['route']}. Gray = reference; green to red = measured surface distance.")
        with st.expander("Interpretation and alignment details"):
            for note in report["warnings"]:
                st.write("• " + note)
            st.json(report["alignment"])
            st.code(np.array2string(np.array(report["scan_to_reference_transform"]), precision=6), language=None)
        archive = io.BytesIO()
        with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED) as bundle:
            for path in output.iterdir():
                if path.is_file():
                    bundle.write(path, arcname=path.name)
        st.download_button("Download full comparison (ZIP)", archive.getvalue(), file_name="cad_cloud_comparison.zip")
        show_download(output / "report.html", "Download interactive HTML report")
        st.caption(f"Saved on this computer: {output}")

with cad_tab:
    st.subheader("Sample a CAD surface into points")
    cad = st.file_uploader("CAD or mesh", type=["step", "stp", "iges", "igs", "stl", "obj", "ply", "off", "glb"], key="convert_cad")
    unit = st.selectbox("Mesh units (STEP/IGES use embedded units)", ["mm", "m", "cm", "in"], key="convert_units")
    count = st.number_input("Number of surface points", min_value=100, max_value=500000, value=30000, step=1000)
    if st.button("Convert CAD → point cloud", disabled=cad is None):
        try:
            output = new_output()
            with st.spinner("Tessellating and sampling the reference…"):
                mesh = read_mesh(upload_file(cad), unit)
                write_cloud(output / "cad_sampled.ply", sample_mesh(mesh, int(count)))
            st.success(f"Created {int(count):,} surface points in millimetres.")
            show_download(output / "cad_sampled.ply", "Download point cloud (PLY)")
        except Exception as error:
            st.error(str(error))

with mesh_tab:
    st.subheader("Reconstruct a scan surface")
    st.caption("Output is an approximate triangle mesh. Optional STEP export contains faceted faces; it does not recover design features or an editable feature tree.")
    cloud = st.file_uploader("Point cloud", type=["ply", "pcd", "xyz", "txt", "csv", "npy", "npz"], key="convert_cloud")
    unit = st.selectbox("Point cloud units", ["mm", "m", "cm", "in"], key="mesh_units")
    method = st.selectbox("Surface method", ["ball_pivoting", "poisson"], key="mesh_method")
    size = st.number_input("Reconstruction voxel size (mm)", min_value=.01, value=1., format="%.2f", key="mesh_voxel")
    faceted = st.checkbox("Also export faceted STEP (up to 30,000 triangles)")
    if st.button("Reconstruct point cloud → surface", disabled=cloud is None):
        try:
            output = new_output()
            with st.spinner("Estimating normals and reconstructing the surface…"):
                mesh = reconstruct(read_cloud(upload_file(cloud), unit), method, size)
                for extension in ("ply", "stl", "obj"):
                    save_mesh(output / ("reconstructed." + extension), mesh)
                if faceted:
                    write_faceted_step(output / "reconstructed_faceted.step", mesh)
            st.success(f"Reconstructed {len(mesh.triangles):,} triangles. Output units: mm.")
            for path in sorted(output.iterdir()):
                show_download(path, "Download " + path.suffix.upper()[1:])
        except Exception as error:
            st.error(str(error))
