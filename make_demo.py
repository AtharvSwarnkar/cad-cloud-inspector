"""Generate a real STEP reference and controlled paired prototype scans."""
import copy
import json
from pathlib import Path
import numpy as np
import open3d as o3d
from inspector.geometry import read_mesh, sample_mesh, save_mesh, write_cloud, cloud_from_array


def main():
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse, BRepAlgoAPI_Cut
    from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
    from OCP.IGESControl import IGESControl_Writer
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.gp import gp_Pnt, gp_Ax2, gp_Dir
    output = Path(__file__).resolve().parent / "data" / "generated_part"
    output.mkdir(parents=True, exist_ok=True)
    cad_dir, cloud_dir = output / "cad_models", output / "point_clouds"
    cad_dir.mkdir(exist_ok=True)
    cloud_dir.mkdir(exist_ok=True)
    shape = BRepPrimAPI_MakeBox(100, 60, 12).Shape()
    upright = BRepPrimAPI_MakeBox(gp_Pnt(0, 45, 12), 20, 15, 55).Shape()
    boss = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(65, 30, 12), gp_Dir(0, 0, 1)), 15, 20).Shape()
    shape = BRepAlgoAPI_Fuse(BRepAlgoAPI_Fuse(shape, upright).Shape(), boss).Shape()
    for x, y, radius, height in [(65, 30, 7, 35), (15, 15, 3, 15), (85, 15, 3, 15)]:
        cutter = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, -1), gp_Dir(0, 0, 1)), radius, height + 1).Shape()
        shape = BRepAlgoAPI_Cut(shape, cutter).Shape()
    writer = STEPControl_Writer()
    writer.Transfer(shape, STEPControl_AsIs)
    if writer.Write(str(cad_dir / "reference.step")) != IFSelect_RetDone:
        raise RuntimeError("Could not write generated STEP")
    writer_iges = IGESControl_Writer("MM", 0)
    writer_iges.AddShape(shape)
    if not writer_iges.Write(str(cad_dir / "reference.iges")):
        raise RuntimeError("Could not write generated IGES")
    mesh = read_mesh(cad_dir / "reference.step")
    save_mesh(cad_dir / "reference.stl", mesh)
    sampled = sample_mesh(mesh, 40000)
    points = np.asarray(sampled.points).copy()
    rng = np.random.default_rng(42)
    healthy = points + rng.normal(0, .03, points.shape)
    changed = healthy.copy()
    patch = (points[:, 0] > 30) & (points[:, 0] < 52) & (points[:, 1] > 10) & (points[:, 1] < 40) & (np.abs(points[:, 2] - 12) < .01)
    changed[patch, 2] += 3.0
    transform = np.eye(4)
    transform[:3, :3] = o3d.geometry.get_rotation_matrix_from_xyz((.17, -.25, .31))
    transform[:3, 3] = [18, -12, 9]
    for name, array in [("scan_healthy", healthy), ("scan_changed", changed),
                        ("scan_partial", healthy[points[:, 0] < 50])]:
        cloud = cloud_from_array(array).transform(transform)
        write_cloud(cloud_dir / f"{name}.ply", cloud)
    np.savetxt(output / "known_scan_to_cad.csv", np.linalg.inv(transform), delimiter=",")
    manifest = {"purpose": "Generated general geometry, not railway data", "unit": "mm",
        "noise_sigma_mm": .03, "changed_patch_offset_mm": 3.0,
        "changed_points": int(patch.sum()), "total_points": len(points),
        "scans_are_simulated": True,
        "known_scan_to_reference_transform": np.linalg.inv(transform).tolist()}
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2))
    print(json.dumps(manifest, indent=2), flush=True)


if __name__ == "__main__":
    main()
