"""Command-line conversions and comparisons. All generated geometry uses mm."""
import argparse
import json
from pathlib import Path
import numpy as np

from inspector.geometry import (read_cloud, read_mesh, reconstruct, sample_mesh, save_mesh,
                                write_cloud, write_faceted_step)
from inspector.comparison import compare


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    cad = commands.add_parser("cad-to-cloud", help="Sample STEP/IGES/mesh surfaces into a cloud")
    cad.add_argument("input", type=Path); cad.add_argument("output", type=Path)
    cad.add_argument("--unit", choices=["mm", "cm", "m", "in"], default="mm", help="Mesh input units; STEP/IGES use their embedded units")
    cad.add_argument("--samples", type=int, default=30000)
    cad.add_argument("--tessellation-mm", type=float, default=.05)
    mesh = commands.add_parser("cloud-to-mesh", help="Reconstruct a triangle surface; optional faceted STEP export")
    mesh.add_argument("input", type=Path); mesh.add_argument("output", type=Path)
    mesh.add_argument("--unit", choices=["mm", "cm", "m", "in"], default="mm")
    mesh.add_argument("--method", choices=["ball_pivoting", "poisson"], default="ball_pivoting")
    mesh.add_argument("--voxel-mm", type=float, default=.5)
    mesh.add_argument("--depth", type=int, default=8)
    mesh.add_argument("--faceted-step", type=Path)
    comparison = commands.add_parser("compare", help="Align a scan to CAD/mesh and export deviation reports")
    comparison.add_argument("scan", type=Path); comparison.add_argument("reference", type=Path)
    comparison.add_argument("--output", type=Path, default=Path("outputs/comparison"))
    comparison.add_argument("--scan-unit", choices=["mm", "cm", "m", "in"], default="mm")
    comparison.add_argument("--reference-unit", choices=["mm", "cm", "m", "in"], default="mm")
    comparison.add_argument("--reference-kind", choices=["surface", "cloud"], default="surface")
    comparison.add_argument("--tolerance-mm", type=float, default=.5)
    comparison.add_argument("--voxel-mm", type=float, default=1)
    comparison.add_argument("--coverage-radius-mm", type=float, default=3)
    comparison.add_argument("--min-coverage", type=float, default=.9)
    comparison.add_argument("--allowed-outlier-fraction", type=float, default=.01)
    comparison.add_argument("--alignment", choices=["auto", "none", "icp", "global"], default="auto", help="Automatic size-aware alignment; legacy overrides for scripted datum workflows")
    comparison.add_argument("--route", choices=["direct", "reconstructed"], default="direct")
    comparison.add_argument("--reconstruction", choices=["ball_pivoting", "poisson"], default="ball_pivoting")
    comparison.add_argument("--sample-count", type=int, default=30000)
    comparison.add_argument("--initial-transform", type=Path, help="CSV rigid transform mapping scan-mm to reference-mm")
    comparison.add_argument("--tessellation-mm", type=float, default=.05)
    args = parser.parse_args()
    if args.command == "cad-to-cloud":
        surface = read_mesh(args.input, args.unit, args.tessellation_mm)
        write_cloud(args.output, sample_mesh(surface, args.samples))
        print(json.dumps({"output": str(args.output), "points": args.samples, "unit": "mm"}))
    elif args.command == "cloud-to-mesh":
        surface = reconstruct(read_cloud(args.input, args.unit), args.method, args.voxel_mm, args.depth)
        save_mesh(args.output, surface)
        if args.faceted_step:
            write_faceted_step(args.faceted_step, surface)
        print(json.dumps({"output": str(args.output), "triangles": len(surface.triangles), "unit": "mm",
                          "note": "Approximate surface; no parametric design features recovered"}))
    else:
        initial = np.loadtxt(args.initial_transform, delimiter=",") if args.initial_transform else None
        report = compare(args.scan, args.reference, args.output, scan_unit=args.scan_unit,
            reference_unit=args.reference_unit, tolerance_mm=args.tolerance_mm, voxel_mm=args.voxel_mm,
            coverage_radius_mm=args.coverage_radius_mm, min_coverage=args.min_coverage,
            allowed_outlier_fraction=args.allowed_outlier_fraction, alignment=args.alignment,
            route=args.route, reconstruction=args.reconstruction, sample_count=args.sample_count,
            initial=initial, tessellation_mm=args.tessellation_mm, reference_kind=args.reference_kind)
        print(json.dumps({"assessment": report["assessment"],
                          "coverage": report["reference_coverage_fraction"],
                          "scan_to_surface": report["scan_to_reference_surface"],
                          "report": str(args.output / "report.html")}, indent=2))


if __name__ == "__main__":
    main()
