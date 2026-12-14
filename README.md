# CAD / Cloud Inspector

A general geometric comparison prototype with a local upload interface and command-line tools. It supports both directions:

1. **CAD → sampled point cloud → compare** with a measured cloud.
2. **Point cloud → reconstructed 3D surface → compare** with a reference CAD/mesh.

The recommended inspection route measures original scan points directly against reference triangles, avoiding unnecessary reconstruction and nearest-sample bias. This is a geometry pipeline; no model training is required.

**Point-cloud reconstruction produces an approximate mesh, not the original parametric CAD model.** Optional faceted STEP export contains triangular faces and does not recover sketches, dimensions, analytic features or a CAD feature tree.

## Start locally

Use Python 3.11. From this repository folder:

```powershell
python -m venv .venv
& '.\.venv\Scripts\python.exe' -m pip install --upgrade pip
& '.\.venv\Scripts\python.exe' -m pip install -r requirements.txt -r requirements-cad.txt
& '.\.venv\Scripts\python.exe' make_demo.py
& '.\.venv\Scripts\python.exe' download_demo.py
& '.\.venv\Scripts\python.exe' -m streamlit run app.py --server.port 8503
```

Open **http://127.0.0.1:8503**. After setup, double-click `START_INTERFACE.cmd`. Keep the terminal running; Ctrl+C stops the app. Linux/macOS users can use `.venv/bin/python` in place of `.venv/Scripts/python.exe`. Linux headless machines may need `libegl1` and `libgl1` system packages for Open3D.

The CAD package is optional for mesh-only workflows, but is needed for STEP/IGES, faceted STEP export and the generated CAD demo. Original installed versions are in `requirements-lock.txt`.

## Try the interface

1. In **Compare scan ↔ reference**, choose **Generated CAD part**.
2. Select the changed, healthy, or partial-scan scenario.
3. Keep the initial settings: tolerance **0.5 mm**, alignment voxel **1 mm**, coverage radius **2 mm**, and automatic global alignment.
4. Click **Align and compare**. Inspect the reference overlay, deviation heatmap, measured errors and coverage.
5. Download the interactive HTML report or the full ZIP of JSON, CSV and PLY results.

The other tabs convert CAD to point clouds and reconstruct surfaces from clouds. Choose **Upload a pair** for your own files; select a CAD/triangle-surface reference or a sampled CAD point-cloud reference. Set units explicitly. STEP/IGES embedded units are converted to millimetres by OpenCascade; mesh formats and point clouds need the correct unit selector.

For the **Stanford Bunny** example, use the downloaded original scan and reference mesh. Their source coordinates are in **metres**. They are partial real range scans, so incomplete reference coverage is expected. This dataset is a scanned-object reconstruction, not an engineering CAD design.

## Where the files are

```text
cad-cloud-inspector/
  data/                         # all examples/data excluded from Git
    generated_part/
      cad_models/
        reference.step
        reference.iges
        reference.stl
      point_clouds/
        scan_healthy.ply
        scan_changed.ply
        scan_partial.ply
      known_scan_to_cad.csv
      manifest.json
    stanford_bunny/
      bunny/reconstruction/     # reference PLY meshes
      bunny/data/               # original PLY scans and bun.conf poses
  uploads/                      # local UI uploads; excluded from Git
  outputs/                      # conversions/reports; excluded from Git
  reports/prototype_validation.json  # measured demonstration results only
```

The approximately 4.7 MB Stanford archive is downloaded from the original repository and checked against a pinned SHA256. Dataset source/terms: https://graphics.stanford.edu/data/3Dscanrep/. The downloaded dataset is not redistributed in this Git repository.

The generated example is an asymmetric plate/bracket/boss CAD part with holes. Its paired scans are simulated: 40,000 surface points, Gaussian coordinate noise of 0.03 mm, a known rigid pose, and a local 3 mm raised patch in the changed case. The partial case deliberately omits part of the geometry. `manifest.json` records ground truth and `known_scan_to_cad.csv` maps scan-mm coordinates into reference-mm coordinates.

## Command-line workflows

### CAD → point cloud

```powershell
& '.\.venv\Scripts\python.exe' cli.py cad-to-cloud data/generated_part/cad_models/reference.step outputs/cad_sampled.ply --samples 50000
```

Reference input: STEP/STP, IGES/IGS, STL, OBJ, PLY meshes, OFF, GLTF or GLB. Use single-file GLB for browser uploads of glTF geometry. The default CAD tessellation deflection is 0.05 mm. For mesh input, add `--unit m` if the source coordinates are metres. Cloud output: PLY, PCD, XYZ, TXT, CSV or NPY, always in **millimetres**.

Compare the sampled CAD point cloud:

```powershell
& '.\.venv\Scripts\python.exe' cli.py compare data/generated_part/point_clouds/scan_changed.ply outputs/cad_sampled.ply --reference-kind cloud --output outputs/cloud_comparison --alignment global --tolerance-mm 1 --coverage-radius-mm 2
```

Cloud-to-cloud distances include sampling error. Use sufficiently dense sampling and inspect nearest-neighbour spacing. Tolerances appropriate for exact surface distances may be too tight for sparse point-to-point comparisons.

### Recommended: scan → CAD surface comparison

```powershell
& '.\.venv\Scripts\python.exe' cli.py compare data/generated_part/point_clouds/scan_changed.ply data/generated_part/cad_models/reference.step --output outputs/changed --alignment global --tolerance-mm 0.5 --voxel-mm 1 --coverage-radius-mm 2
```

Global registration evaluates PCA pose candidates and FPFH/RANSAC, then refines with multiscale robust point-to-plane ICP. Scale is **not** fitted: dimension changes must remain visible. Use `--alignment icp` for a nearby initial pose. For a known transform:

```powershell
& '.\.venv\Scripts\python.exe' cli.py compare data/generated_part/point_clouds/scan_healthy.ply data/generated_part/cad_models/reference.step --output outputs/known_pose --alignment none --initial-transform data/generated_part/known_scan_to_cad.csv
```

`--alignment none` preserves a datum-aligned pose, optionally applying only the supplied rigid transform. Automatic best-fit alignment can hide assembly pose shifts and can be ambiguous on symmetric/repeated geometry.

### Point cloud → 3D surface

```powershell
& '.\.venv\Scripts\python.exe' cli.py cloud-to-mesh data/generated_part/point_clouds/scan_healthy.ply outputs/reconstructed.ply --method ball_pivoting --voxel-mm 1
```

Choose PLY, STL or OBJ output. Ball pivoting is the default; Poisson (`--method poisson --depth 8`) is also supported. Both estimate and orient normals. Poisson can invent closed surfaces over gaps; ball pivoting can leave holes. Compare results to the original measurements.

Optional **faceted** STEP (maximum 30,000 triangles):

```powershell
& '.\.venv\Scripts\python.exe' cli.py cloud-to-mesh data/generated_part/point_clouds/scan_healthy.ply outputs/coarse_surface.stl --voxel-mm 2 --faceted-step outputs/coarse_faceted.step
```

### Reconstruct, then compare surfaces

```powershell
& '.\.venv\Scripts\python.exe' cli.py compare data/generated_part/point_clouds/scan_healthy.ply data/generated_part/cad_models/reference.step --route reconstructed --reconstruction ball_pivoting --output outputs/reconstructed_comparison --alignment global --voxel-mm 1
```

This adds reconstructed-surface measurements in both directions. The principal assessment and reference coverage still use original scan points, so meshing cannot turn unobserved areas into confirmed measurements.

### Real dataset example

```powershell
& '.\.venv\Scripts\python.exe' cli.py compare data/stanford_bunny/bunny/data/bun000.ply data/stanford_bunny/bunny/reconstruction/bun_zipper.ply --scan-unit m --reference-unit m --output outputs/bunny --alignment global --tolerance-mm 1 --voxel-mm 2 --coverage-radius-mm 3
```

## Understanding the output

Every comparison writes:

- `report.html`: standalone interactive 3D report; Plotly is embedded, so it can be opened offline.
- `report.json`: settings, metrics, assessment, transform and interpretation notes.
- `aligned_scan_heatmap.ply`: aligned measured points, coloured green to red by deviation.
- `reference_sampled.ply`: reference surface points in mm.
- `scan_deviations.csv`: XYZ, unsigned deviation in mm, and outside-tolerance flag.
- `reference_coverage.csv`: sampled reference locations and distance to original scan support.
- `scan_to_reference_transform.csv`: rigid 4×4 transform from scan-mm to reference-mm coordinates.
- `reconstructed_scan.ply/.stl`: additional outputs for the reconstructed route.

Use a separate output directory for each comparison. Surface distances are unsigned point-to-triangle distances, not signed material gain/loss. The tool does not report RDSO conformity or automatic engineering pass/fail.

Assessments:

| Assessment | Meaning |
|---|---|
| `OBSERVED_DEVIATIONS_FOUND` | More than the allowed fraction of measured points exceeds the tolerance. |
| `INSUFFICIENT_COVERAGE` | The observed points may agree, but the reference coverage requirement is unmet. |
| `ALIGNMENT_REVIEW_REQUIRED` | Automatic/refined alignment has low measured overlap. |
| `OBSERVED_SURFACES_WITHIN_TOLERANCE` | Observed distances and the configured coverage criterion are met; this is not certified conformity. |

Default allowed outside-tolerance fraction is 1%, required reference coverage is 90%, and coverage is measured within the configured coverage radius. Those settings are prototype choices, not validated acceptance criteria. Unobserved reference areas can mean occlusion, incomplete capture **or** actual missing geometry; the scan alone cannot distinguish them. Registration inlier RMSE is not the same metric as the final surface deviation.

## Validation

```powershell
& '.\.venv\Scripts\python.exe' -m unittest discover -s tests -v
```

Tests cover exact point-to-triangle distances, units, rejecting scale transforms, recovering a known pose, healthy/deformed/partial cases, cloud-to-cloud comparison, both reconstruction methods, and STEP/IGES round trips. See [reports/prototype_validation.json](reports/prototype_validation.json) for the measured demonstrations. No actual railway data has been used.

## References

- Open3D global registration: https://www.open3d.org/docs/release/tutorial/pipelines/global_registration.html
- Open3D surface reconstruction: https://www.open3d.org/docs/release/tutorial/geometry/surface_reconstruction.html
- CAD kernel: https://github.com/CadQuery/OCP
- Stanford scanning data and usage terms: https://graphics.stanford.edu/data/3Dscanrep/
