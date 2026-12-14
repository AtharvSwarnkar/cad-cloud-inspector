import copy
import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from types import SimpleNamespace

import numpy as np
import open3d as o3d

from inspector.geometry import (cloud_from_array, read_cloud, read_mesh, reconstruct, sample_mesh,
    save_mesh, surface_distances, write_cloud, write_faceted_step)
from inspector.registration import align, validate_transform
from inspector.comparison import compare


class GeometryTests(unittest.TestCase):
    def test_small_thin_part_does_not_drift_with_default_voxel(self):
        mesh = o3d.geometry.TriangleMesh.create_cylinder(radius=1.5, height=.3)
        target = sample_mesh(mesh, 5000)
        source = copy.deepcopy(target)
        # Reproduce an unstable ICP solver returning a huge rigid translation.
        divergent = np.eye(4)
        divergent[:3, 3] = [100, -800, 4000]
        with patch.object(o3d.pipelines.registration, "registration_icp",
                          return_value=SimpleNamespace(transformation=divergent)):
            transform, info = align(source, target, voxel_mm=1)
        np.testing.assert_allclose(transform, np.eye(4), atol=1e-12)
        self.assertLess(info["effective_voxel_mm"], .1)
        self.assertEqual(info["fitness"], 1)
        self.assertEqual(info["retained_pose_loss"], 0)
        self.assertGreater(info["rejected_pose_updates"], 0)

    def test_auto_alignment_preserves_changed_and_partial_measurements(self):
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            mesh = o3d.geometry.TriangleMesh.create_box(3, 2, .3)
            save_mesh(folder / "reference.ply", mesh)
            points = np.asarray(sample_mesh(mesh, 8000).points).copy()
            changed = points.copy()
            changed[(points[:, 2] > .2999) & (points[:, 0] > 2), 2] += .4
            for name, scan in [("healthy", points), ("changed", changed),
                               ("partial", points[points[:, 0] < 1.8])]:
                with self.subTest(name=name):
                    write_cloud(folder / "scan.ply", cloud_from_array(scan))
                    report = compare(folder / "scan.ply", folder / "reference.ply", folder / name,
                                     tolerance_mm=.03, coverage_radius_mm=.1, sample_count=5000)
                    self.assertTrue(report["coverage_reliable"])
                    if name == "healthy":
                        self.assertGreater(report["reference_coverage_fraction"], .99)
                        self.assertLess(report["scan_to_reference_surface"]["rms_mm"], .01)
                    elif name == "changed":
                        self.assertEqual(report["assessment"], "OBSERVED_DEVIATIONS_FOUND")
                        self.assertGreater(report["scan_to_reference_surface"]["p95_mm"], .2)
                    else:
                        self.assertLess(report["reference_coverage_fraction"], .8)

    def test_failed_alignment_marks_coverage_unavailable_in_report(self):
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            write_cloud(folder / "scan.ply", sample_mesh(o3d.geometry.TriangleMesh.create_box(), 1000))
            transform = np.eye(4)
            transform[0, 3] = 1000
            with patch("inspector.comparison.align", return_value=(transform, {"fitness": 0})):
                report = compare(folder / "scan.ply", folder / "scan.ply", folder / "report", reference_kind="cloud")
            self.assertFalse(report["coverage_reliable"])
            self.assertEqual(report["reference_coverage_fraction"], 0)
            self.assertIn("Unavailable (alignment failed)", (folder / "report/report.html").read_text(encoding="utf-8"))

    def test_surface_distance_is_not_nearest_vertex_distance(self):
        mesh = o3d.geometry.TriangleMesh.create_box(20, 12, 8)
        points = np.array([[10, 6, 10], [10, 6, 8], [-3, 6, 4]])
        np.testing.assert_allclose(surface_distances(points, mesh), [2, 0, 3], atol=1e-5)

    def test_unit_conversion_and_rigid_validation(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "scan.npy"
            points = np.random.default_rng(42).normal(size=(100, 3)) / 1000
            np.save(path, points)
            np.testing.assert_allclose(np.asarray(read_cloud(path, "m").points), points * 1000)
        scaled = np.eye(4); scaled[0, 0] = 2
        with self.assertRaises(ValueError): validate_transform(scaled)
        with self.assertRaises(ValueError): cloud_from_array(np.zeros((20, 3)))

    def test_global_registration_recovers_rigid_pose(self):
        mesh = o3d.geometry.TriangleMesh.create_box(30, 18, 8)
        extra = o3d.geometry.TriangleMesh.create_box(5, 5, 13).translate((0, 13, 8))
        target = sample_mesh(mesh + extra, 7000)
        known = np.eye(4)
        known[:3, :3] = o3d.geometry.get_rotation_matrix_from_xyz((.2, -.3, .4))
        known[:3, 3] = [12, -8, 4]
        source = copy.deepcopy(target).transform(known)
        transformation, info = align(source, target, .6, "global")
        aligned = copy.deepcopy(source).transform(transformation)
        self.assertGreater(info["fitness"], .95)
        self.assertLess(np.sqrt(np.mean(np.square(aligned.compute_point_cloud_distance(target)))), .15)
        np.testing.assert_allclose(transformation, np.linalg.inv(known), atol=.1)

    def test_healthy_changed_and_partial_assessments(self):
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            mesh = o3d.geometry.TriangleMesh.create_box(20, 12, 8)
            save_mesh(folder / "reference.ply", mesh)
            cloud = sample_mesh(mesh, 9000)
            points = np.asarray(cloud.points).copy()
            changed = points.copy()
            changed[(points[:, 2] > 7.999) & (points[:, 0] > 10), 2] += 1.0
            scenarios = [("healthy", points, "OBSERVED_SURFACES_WITHIN_TOLERANCE"),
                         ("changed", changed, "OBSERVED_DEVIATIONS_FOUND"),
                         ("partial", points[points[:, 0] < 10], "INSUFFICIENT_COVERAGE")]
            for name, array, expected in scenarios:
                with self.subTest(name=name):
                    path = folder / f"{name}.ply"
                    write_cloud(path, cloud_from_array(array))
                    report = compare(path, folder / "reference.ply", folder / name,
                        alignment="none", tolerance_mm=.2, voxel_mm=.5,
                        coverage_radius_mm=1, sample_count=5000)
                    self.assertEqual(report["assessment"], expected)
                    self.assertTrue((folder / name / "report.html").is_file())
                    if name == "partial":
                        self.assertLess(report["reference_coverage_fraction"], .7)

    def test_sampling_and_cloud_to_cloud_route(self):
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            cloud = sample_mesh(o3d.geometry.TriangleMesh.create_sphere(10), 3000)
            write_cloud(folder / "scan.ply", cloud)
            report = compare(folder / "scan.ply", folder / "scan.ply", folder / "report",
                reference_kind="cloud", alignment="none", voxel_mm=1,
                tolerance_mm=.01, coverage_radius_mm=.1)
            self.assertEqual(report["reference_kind"], "cloud")
            self.assertEqual(report["scan_to_reference_surface"]["max_mm"], 0)
            self.assertEqual(report["reference_coverage_fraction"], 1)

    def test_reconstruction_methods(self):
        cloud = sample_mesh(o3d.geometry.TriangleMesh.create_sphere(10, 12), 4000)
        for method in ("ball_pivoting", "poisson"):
            with self.subTest(method=method):
                mesh = reconstruct(cloud, method, .4, depth=6)
                self.assertGreater(len(mesh.triangles), 100)
                self.assertLess(float(np.median(surface_distances(np.asarray(cloud.points), mesh))), .7)

    @unittest.skipUnless(importlib.util.find_spec("OCP"), "Optional OpenCascade support not installed")
    def test_faceted_step_roundtrip_and_iges_import(self):
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            mesh = o3d.geometry.TriangleMesh.create_box(20, 12, 8)
            write_faceted_step(folder / "box.step", mesh)
            restored = read_mesh(folder / "box.step")
            np.testing.assert_allclose(restored.get_axis_aligned_bounding_box().get_extent(), [20, 12, 8], atol=1e-5)
            from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
            from OCP.IGESControl import IGESControl_Writer
            writer = IGESControl_Writer("MM", 0)
            writer.AddShape(BRepPrimAPI_MakeBox(20, 12, 8).Shape())
            self.assertTrue(writer.Write(str(folder / "box.iges")))
            iges = read_mesh(folder / "box.iges")
            np.testing.assert_allclose(iges.get_axis_aligned_bounding_box().get_extent(), [20, 12, 8], atol=1e-5)


if __name__ == "__main__":
    unittest.main()
