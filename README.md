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
& '.\.venv\Scripts\python.exe' -m streamlit run app.py --server.port 8503
```

Open **http://127.0.0.1:8503**. After setup, double-click `START_INTERFACE.cmd`. Keep the terminal running; Ctrl+C stops the app. Linux/macOS users can use `.venv/bin/python` in place of `.venv/Scripts/python.exe`. Linux headless machines may need `libegl1` and `libgl1` system packages for Open3D.

The CAD package is optional for mesh-only workflows, but is needed for STEP/IGES, faceted STEP export and the generated CAD demo. Original installed versions are in `requirements-lock.txt`.

## Use the upload-only interface

1. Upload your **measured point cloud** on the left.
2. Upload the matching **CAD / mesh reference** on the right. Both files are required for comparison.
3. Set units and inspect the two interactive 3D previews. Blue points are the scan; the amber solid surface is the tessellated CAD geometry. Point counts, triangle counts and physical XYZ extents are shown.
4. Optionally expand **Overlay both inputs in their original coordinates**. This view has not been aligned yet.
5. Set tolerance and coverage options (alignment is automatic), then click **Align and compare**.
6. Inspect the aligned scan heatmap against the CAD surface, and download the HTML report or comparison ZIP.

The interface starts empty. The generated-part and Stanford Bunny preset selectors have been removed. It never selects local example files automatically. Each upload can be previewed independently; comparison remains disabled until both files are supplied and parsed. Changing the file pair or input units clears an older result.

The other tabs convert a CAD file to points and reconstruct a surface from a cloud. STEP/IGES use embedded units converted to millimetres; mesh and cloud formats require the correct unit selector. For a sampled CAD cloud, set reference type to **Sampled CAD point cloud**.

## More matching files for manual upload

The [OCCT-MechBench dataset](https://github.com/haiyichen001/OCCT-MechBench) provides mechanical STEP models with matching 65,536-point PLY surface samples, including nuts, bolts, washers, bearings and gears. These source clouds are CAD-sampled synthetic data, not physical scanner captures.

Download and prepare six selected pairs:

```powershell
& '.\.venv\Scripts\python.exe' prepare_upload_pairs.py
```

The server does not support individual archive reads, so the script caches the approximately **75 MB STEP archive and 1.63 GB PLY archive** before extracting selected pairs. It verifies release sizes, published SHA256 digests when available, ZIP member checksums, and CAD/cloud extent agreement. It preserves the source license locally. All dataset files remain excluded from Git.

```text
data/mechanical_upload_pairs/
  cad_models/<part-family>/*.step
  point_clouds/<part-family>/*.ply
  point_clouds/<part-family>/*_simulated_changed.ply
  point_clouds/<part-family>/*_simulated_partial.ply
  upload_pairs.csv     # exact pair paths, mm units and suggested settings
  pairs.json           # provenance, checksums and variant details
  UPLOAD_GUIDE.md      # human-readable file choices
  SOURCE_LICENSE.txt
  archives/           # cached source ZIPs
```

Open `UPLOAD_GUIDE.md` and manually upload a CAD file with its matching cloud. Use mm input units. The script also creates clearly labelled simulated raised-patch and partial-coverage cloud variants; these are not observed defects from real scans. Suggested tolerances/voxel sizes in `upload_pairs.csv` are prototype starting points, not engineering acceptance rules.

To extract only source pairs, use `--no-variants`. To choose fewer families, for example:

```powershell
& '.\.venv\Scripts\python.exe' prepare_upload_pairs.py --families HexHeadBolt PlainWasher
```

Existing locally downloaded validation data is not loaded by the interface. `make_demo.py` and `download_demo.py` remain optional CLI utilities for reproducing the historical validation measurements recorded in `reports/prototype_validation.json`.

## Local storage

- `uploads/`: manually uploaded originals, stored by content hash.
- `outputs/`: conversions, aligned geometry, CSV measurements, and interactive reports.
- `data/`: downloaded/generated data, including the separate CAD and cloud folders above.

All three directories are excluded from Git. Viewers may downsample dense clouds or simplify the displayed mesh for responsiveness; full input geometry is used for comparison.

## Command-line workflows

### CAD → point cloud

```powershell
& '.\.venv\Scripts\python.exe' cli.py cad-to-cloud my_reference.step outputs/cad_sampled.ply --samples 50000
```

Reference input: STEP/STP, IGES/IGS, STL, OBJ, PLY meshes, OFF, GLTF or GLB. Use single-file GLB for browser uploads of glTF geometry. The default CAD tessellation deflection is 0.05 mm. For mesh input, add `--unit m` if the source coordinates are metres. Cloud output: PLY, PCD, XYZ, TXT, CSV or NPY, always in **millimetres**.

Compare the sampled CAD point cloud:

```powershell
& '.\.venv\Scripts\python.exe' cli.py compare my_scan.ply outputs/cad_sampled.ply --reference-kind cloud --output outputs/cloud_comparison --alignment auto --tolerance-mm 1 --coverage-radius-mm 2
```

Cloud-to-cloud distances include sampling error. Use sufficiently dense sampling and inspect nearest-neighbour spacing. Tolerances appropriate for exact surface distances may be too tight for sparse point-to-point comparisons.

### Recommended: scan → CAD surface comparison

```powershell
& '.\.venv\Scripts\python.exe' cli.py compare my_scan.ply my_reference.step --output outputs/changed --alignment auto --tolerance-mm 0.5 --voxel-mm 1 --coverage-radius-mm 2
```

The app uses one automatic alignment pipeline for every upload pair. Processing resolution adapts to object size. Already aligned inputs are retained, and every PCA/FPFH candidate and multiscale point-to-plane/point-to-point refinement is checked against the same fine-resolution points. Updates that worsen the fit are rejected. Scale is **not** fitted: dimension changes must remain visible. Failed alignment displays coverage as unavailable instead of presenting a misleading zero. The JSON/CSV retain the diagnostic measurements.

The CLI defaults to the same automatic pipeline; legacy overrides are retained for scripted datum workflows. For a known transform:

```powershell
& '.\.venv\Scripts\python.exe' cli.py compare my_scan.ply my_reference.step --output outputs/known_pose --alignment none --initial-transform my_scan_to_cad_transform.csv
```

`--alignment none` preserves a datum-aligned pose, optionally applying only the supplied rigid transform. Automatic best-fit alignment can hide assembly pose shifts and can be ambiguous on symmetric/repeated geometry.

### Point cloud → 3D surface

```powershell
& '.\.venv\Scripts\python.exe' cli.py cloud-to-mesh my_scan.ply outputs/reconstructed.ply --method ball_pivoting --voxel-mm 1
```

Choose PLY, STL or OBJ output. Ball pivoting is the default; Poisson (`--method poisson --depth 8`) is also supported. Both estimate and orient normals. Poisson can invent closed surfaces over gaps; ball pivoting can leave holes. Compare results to the original measurements.

Optional **faceted** STEP (maximum 30,000 triangles):

```powershell
& '.\.venv\Scripts\python.exe' cli.py cloud-to-mesh my_scan.ply outputs/coarse_surface.stl --voxel-mm 2 --faceted-step outputs/coarse_faceted.step
```

### Reconstruct, then compare surfaces

```powershell
& '.\.venv\Scripts\python.exe' cli.py compare my_scan.ply my_reference.step --route reconstructed --reconstruction ball_pivoting --output outputs/reconstructed_comparison --alignment auto --voxel-mm 1
```

This adds reconstructed-surface measurements in both directions. The principal assessment and reference coverage still use original scan points, so meshing cannot turn unobserved areas into confirmed measurements.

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

Tests cover exact point-to-triangle distances, units, rejecting scale transforms, recovering a known pose, healthy/deformed/partial cases, cloud-to-cloud comparison, both reconstruction methods, STEP/IGES round trips, mandatory paired uploads, preview rendering and stale-result clearing. See [reports/prototype_validation.json](reports/prototype_validation.json) for the measured demonstrations. No actual railway data has been used.

## References

- Open3D global registration: https://www.open3d.org/docs/release/tutorial/pipelines/global_registration.html
- Open3D surface reconstruction: https://www.open3d.org/docs/release/tutorial/geometry/surface_reconstruction.html
- CAD kernel: https://github.com/CadQuery/OCP
- Stanford scanning data and usage terms: https://graphics.stanford.edu/data/3Dscanrep/
