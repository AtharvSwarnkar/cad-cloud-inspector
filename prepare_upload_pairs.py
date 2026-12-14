"""Download selected OCCT-MechBench CAD/cloud pairs for manual upload.

Release archives do not support HTTP range reads, so the complete STEP and PLY
archives are cached locally. Only selected matching objects are extracted.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import zipfile

import numpy as np
import open3d as o3d
import requests

from inspector.geometry import cloud_from_array, read_cloud, read_mesh, write_cloud

ROOT = Path(__file__).resolve().parent / "data" / "mechanical_upload_pairs"
REPO = "haiyichen001/OCCT-MechBench"
FAMILIES = ["HexagonNut", "HexHeadBolt", "SocketHeadCapScrew", "PlainWasher", "DeepGrooveBallBearing", "SpurGear"]


def sha256(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def download_archive(asset):
    folder = ROOT / "archives"
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / asset["name"]
    if not path.exists() or path.stat().st_size != asset["size"]:
        temporary = path.with_suffix(".zip.partial")
        print(f"Downloading {asset['name']} ({asset['size'] / 1e6:.0f} MB)…", flush=True)
        with requests.get(asset["browser_download_url"], stream=True, timeout=120) as response:
            response.raise_for_status()
            with temporary.open("wb") as output:
                for block in response.iter_content(8 * 1024 * 1024):
                    output.write(block)
        if temporary.stat().st_size != asset["size"]:
            raise ValueError("Archive size does not match release metadata")
        temporary.replace(path)
    digest = sha256(path)
    if asset.get("digest") and asset["digest"] != "sha256:" + digest:
        raise ValueError("Archive SHA256 does not match GitHub's published digest")
    return path, digest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--families", nargs="+", choices=FAMILIES, default=FAMILIES)
    parser.add_argument("--no-variants", action="store_true", help="Extract only provided STEP/PLY pairs")
    args = parser.parse_args()
    response = requests.get(f"https://api.github.com/repos/{REPO}/releases/tags/v1.0", timeout=30)
    response.raise_for_status()
    assets = {a["name"]: a for a in response.json()["assets"]}
    archives = {}
    digests = {}
    for format in ("step", "ply"):
        archives[format], digests[format] = download_archive(assets[f"OCCT-MechBench-{format}.zip"])
    ROOT.mkdir(parents=True, exist_ok=True)
    rows = []
    with zipfile.ZipFile(archives["step"]) as cad_zip, zipfile.ZipFile(archives["ply"]) as cloud_zip:
        cloud_members = {Path(name).stem.removesuffix("_65536"): name for name in cloud_zip.namelist() if name.lower().endswith(".ply")}
        cad_members = sorted(n for n in cad_zip.namelist() if n.lower().endswith((".step", ".stp")))
        for family in args.families:
            matches = [n for n in cad_members if Path(n).stem.startswith(family + "_") and Path(n).stem in cloud_members]
            if not matches:
                raise ValueError(f"No matching STEP/PLY pair found for {family}")
            member = matches[0]
            stem = Path(member).stem
            cad_path = ROOT / "cad_models" / family / Path(member).name
            cloud_path = ROOT / "point_clouds" / family / (stem + ".ply")
            cad_path.parent.mkdir(parents=True, exist_ok=True)
            cloud_path.parent.mkdir(parents=True, exist_ok=True)
            cad_path.write_bytes(cad_zip.read(member))
            cloud_path.write_bytes(cloud_zip.read(cloud_members[stem]))
            mesh, cloud = read_mesh(cad_path), read_cloud(cloud_path)
            points = np.asarray(cloud.points).copy()
            cad_size = np.asarray(mesh.get_axis_aligned_bounding_box().get_extent())
            cloud_size = np.ptp(points, axis=0)
            if not np.allclose(cad_size, cloud_size, rtol=.08, atol=.1):
                raise ValueError(f"CAD/cloud extents differ for {stem}; check source units before use")
            diagonal = float(np.linalg.norm(cad_size))
            tolerance = max(.03, diagonal * .001)
            voxel = max(.1, diagonal / 100)
            offset = max(.5, diagonal * .015)
            row = {"part": family, "sample_id": stem, "cad_file": cad_path.relative_to(ROOT).as_posix(),
                "point_cloud_file": cloud_path.relative_to(ROOT).as_posix(), "input_units": "mm",
                "points": len(points), "suggested_tolerance_mm": round(tolerance, 4),
                "suggested_voxel_mm": round(voxel, 4), "suggested_coverage_radius_mm": round(voxel * 3, 4),
                "provided_cloud_type": "CAD-sampled source data, not a physical scan",
                "cad_sha256": sha256(cad_path), "cloud_sha256": sha256(cloud_path),
                "source_step_member": member, "source_ply_member": cloud_members[stem]}
            if not args.no_variants:
                scene = o3d.t.geometry.RaycastingScene()
                scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
                normals = scene.compute_closest_points(o3d.core.Tensor(points.astype(np.float32)))["primitive_normals"].numpy()
                patch = (points[:, 0] > np.quantile(points[:, 0], .75)) & (points[:, 1] > np.quantile(points[:, 1], .25)) & (points[:, 1] < np.quantile(points[:, 1], .75))
                if patch.sum() < 20:
                    patch = points[:, 0] >= np.quantile(points[:, 0], .9)
                changed = points.copy()
                changed[patch] += normals[patch] * offset
                changed_path = cloud_path.with_name(stem + "_simulated_changed.ply")
                partial_path = cloud_path.with_name(stem + "_simulated_partial.ply")
                write_cloud(changed_path, cloud_from_array(changed))
                write_cloud(partial_path, cloud_from_array(points[points[:, 0] < np.quantile(points[:, 0], .6)]))
                row.update({"simulated_changed_file": changed_path.relative_to(ROOT).as_posix(),
                            "simulated_partial_file": partial_path.relative_to(ROOT).as_posix(),
                            "simulated_patch_offset_mm": round(offset, 4), "modified_points": int(patch.sum())})
            rows.append(row)
            print(f"Prepared {family}: {len(points):,} points + {len(mesh.triangles):,} triangles", flush=True)
    manifest = {"source": f"https://github.com/{REPO}", "release": "v1.0", "license": "MIT (source repository)",
                "archives_sha256": digests, "note": "Source clouds are CAD surface samples. Changed/partial variants are explicitly simulated locally.", "pairs": rows}
    (ROOT / "pairs.json").write_text(json.dumps(manifest, indent=2))
    with (ROOT / "upload_pairs.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    license_response = requests.get(f"https://raw.githubusercontent.com/{REPO}/main/LICENSE", timeout=30)
    license_response.raise_for_status()
    (ROOT / "SOURCE_LICENSE.txt").write_text(license_response.text)
    guide = "# Upload pairs\n\nChoose one CAD file and its matching cloud manually in the interface. All inputs use mm.\n\n"
    guide += "Source: https://github.com/" + REPO + ". Provided clouds are synthetic CAD surface samples, not real scanner captures.\n\n"
    guide += "`_simulated_changed` and `_simulated_partial` are local test variants. See upload_pairs.csv for suggested settings.\n\n"
    for row in rows:
        guide += f"## {row['part']}\n\nCAD: `{row['cad_file']}`\n\nPoint cloud: `{row['point_cloud_file']}`\n\n"
    (ROOT / "UPLOAD_GUIDE.md").write_text(guide)
    print(f"\nReady: {ROOT}\nSee UPLOAD_GUIDE.md and upload_pairs.csv.", flush=True)


if __name__ == "__main__":
    main()
