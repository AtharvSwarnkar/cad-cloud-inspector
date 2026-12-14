import copy
import json
from pathlib import Path
import numpy as np
import open3d as o3d
from .geometry import (CAD_FORMATS, positive, read_cloud, read_mesh, reconstruct,
                       sample_mesh, save_mesh, surface_distances, write_cloud)
from .registration import align


def statistics(distances, tolerance):
    return {"mean_mm": float(np.mean(distances)), "rms_mm": float(np.sqrt(np.mean(distances ** 2))),
            "median_mm": float(np.median(distances)), "p95_mm": float(np.quantile(distances, .95)),
            "p99_mm": float(np.quantile(distances, .99)), "max_mm": float(np.max(distances)),
            "outside_tolerance_fraction": float(np.mean(distances > tolerance))}


def compare(scan_path, reference_path, output, *, scan_unit="mm", reference_unit="mm",
            tolerance_mm=.5, voxel_mm=1.0, coverage_radius_mm=3.0,
            min_coverage=.9, allowed_outlier_fraction=.01, alignment="auto",
            route="direct", reconstruction="ball_pivoting", sample_count=30000,
            initial=None, tessellation_mm=.05, reference_kind="surface"):
    positive(tolerance_mm, "Tolerance")
    positive(voxel_mm, "Alignment voxel size")
    positive(coverage_radius_mm, "Coverage radius")
    positive(tessellation_mm, "Tessellation deflection")
    if route not in {"direct", "reconstructed"}:
        raise ValueError("Comparison route must be direct or reconstructed")
    if reference_kind not in {"surface", "cloud"}:
        raise ValueError("Reference kind must be surface or cloud")
    if not 0 <= allowed_outlier_fraction <= 1 or not 0 <= min_coverage <= 1:
        raise ValueError("Coverage and outlier fractions must be between zero and one")
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    scan = read_cloud(scan_path, scan_unit)
    reference = read_mesh(reference_path, reference_unit, tessellation_mm) if reference_kind == "surface" else None
    sampled = sample_mesh(reference, sample_count) if reference is not None else read_cloud(reference_path, reference_unit)
    transform, alignment_info = align(scan, sampled, voxel_mm, alignment, initial)
    aligned = copy.deepcopy(scan).transform(transform)
    points = np.asarray(aligned.points)
    observed_distances = surface_distances(points, reference) if reference is not None else np.asarray(aligned.compute_point_cloud_distance(sampled))
    # Reverse direction uses ORIGINAL scan support, not invented reconstructed surfaces.
    reverse = np.asarray(sampled.compute_point_cloud_distance(aligned))
    coverage_mask = reverse <= coverage_radius_mm
    coverage = float(np.mean(coverage_mask))
    metrics = statistics(observed_distances, tolerance_mm)
    warnings = ["Unobserved reference areas may be occluded or unscanned; they are not automatically missing material.",
                "Automatic best-fit alignment removes rigid pose differences; it does not measure assembly placement relative to external datums.",
                "Symmetric or repeated geometry can have ambiguous automatic poses. Inspect the aligned overlay.",
                "Distances are unsigned. The distance_definition field distinguishes point-to-surface from sampled-point measurements. Distances do not identify inward versus outward material changes."]
    if reference is None:
        warnings.append("Cloud-to-cloud distances depend on sampling density. Sparse reference samples can look like deviations even when the underlying surfaces match. Surface comparison avoids this sampling bias.")
    if reference is not None and Path(reference_path).suffix.lower() in CAD_FORMATS:
        warnings.append("STEP/IGES are transferred into millimetres by OpenCascade. The mesh reference-unit selector does not override embedded CAD units.")
        if tessellation_mm > tolerance_mm / 5:
            warnings.append("CAD tessellation deflection is large compared with the tolerance. Reduce it before interpreting the report.")
    if alignment != "none" and alignment_info["fitness"] < .35:
        assessment = "ALIGNMENT_REVIEW_REQUIRED"
    elif metrics["outside_tolerance_fraction"] > allowed_outlier_fraction:
        assessment = "OBSERVED_DEVIATIONS_FOUND"
    elif coverage < min_coverage:
        assessment = "INSUFFICIENT_COVERAGE"
    else:
        assessment = "OBSERVED_SURFACES_WITHIN_TOLERANCE"
    if coverage < min_coverage:
        warnings.append("Coverage is below the configured requirement; this comparison cannot establish full-part conformity.")
    if np.ptp(points, axis=0).max() / max(np.ptp(np.asarray(sampled.points), axis=0).max(), 1e-12) > 3:
        warnings.append("Scan/reference extents differ greatly. Check units, object selection and background points.")
    report = {
        "prototype": True, "assessment": assessment, "route": route, "length_unit": "mm",
        "scan_points": len(points), "reference_triangles": len(reference.triangles) if reference is not None else 0,
        "reference_kind": reference_kind,
        "distance_definition": "unsigned point-to-triangle surface" if reference is not None else "point-to-nearest-reference-point",
        "reference_samples": len(sampled.points), "tolerance_mm": tolerance_mm,
        "coverage_radius_mm": coverage_radius_mm, "minimum_required_coverage": min_coverage,
        "allowed_outlier_fraction": allowed_outlier_fraction,
        "reference_coverage_fraction": coverage,
        "coverage_reliable": assessment != "ALIGNMENT_REVIEW_REQUIRED",
        "unobserved_or_missing_reference_fraction": 1 - coverage,
        "scan_to_reference_surface": metrics,
        "reference_samples_to_original_scan": statistics(reverse, tolerance_mm),
        "alignment": alignment_info, "scan_to_reference_transform": transform.tolist(),
        "reference_input_units": "embedded CAD units converted to mm" if Path(reference_path).suffix.lower() in CAD_FORMATS else reference_unit,
        "scan_input_units": scan_unit, "tessellation_deflection_mm": tessellation_mm,
        "warnings": warnings,
    }
    if not report["coverage_reliable"]:
        report["warnings"].append("Alignment has insufficient overlap. The coverage value is diagnostic only and must not be interpreted as actual missing surface coverage.")
    if route == "reconstructed":
        reconstructed = reconstruct(aligned, reconstruction, voxel_mm)
        save_mesh(output / "reconstructed_scan.ply", reconstructed)
        save_mesh(output / "reconstructed_scan.stl", reconstructed)
        surface_samples = sample_mesh(reconstructed, sample_count)
        support = np.asarray(surface_samples.compute_point_cloud_distance(aligned)) <= coverage_radius_mm
        distances = surface_distances(np.asarray(surface_samples.points), reference) if reference is not None else np.asarray(surface_samples.compute_point_cloud_distance(sampled))
        report["reconstructed_surface_to_reference"] = statistics(distances[support], tolerance_mm) if support.any() else None
        report["reconstructed_samples_supported_by_scan_fraction"] = float(np.mean(support))
        report["reference_to_reconstructed_surface"] = statistics(surface_distances(np.asarray(sampled.points), reconstructed), tolerance_mm)
        report["warnings"].append("Reconstruction is an approximate triangle surface, not recovered parametric CAD. Meshing can smooth defects or bridge holes. The assessment and coverage still use original measured scan points.")
    colors = np.column_stack([np.clip(observed_distances / tolerance_mm, 0, 1),
                              1 - np.clip(observed_distances / tolerance_mm, 0, 1), np.full(len(points), .15)])
    aligned.colors = o3d.utility.Vector3dVector(colors)
    write_cloud(output / "aligned_scan_heatmap.ply", aligned)
    write_cloud(output / "reference_sampled.ply", sampled)
    np.savetxt(output / "scan_to_reference_transform.csv", transform, delimiter=",")
    np.savetxt(output / "scan_deviations.csv", np.column_stack([points, observed_distances, observed_distances > tolerance_mm]),
               delimiter=",", header="x_mm,y_mm,z_mm,unsigned_distance_mm,outside_tolerance", comments="", fmt="%.8g")
    np.savetxt(output / "reference_coverage.csv", np.column_stack([np.asarray(sampled.points), reverse, coverage_mask]),
               delimiter=",", header="x_mm,y_mm,z_mm,distance_to_original_scan_mm,observed", comments="", fmt="%.8g")
    (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    from .reporting import write_html_report
    write_html_report(output / "report.html", report, aligned, sampled, observed_distances, reference_mesh=reference)
    return report
