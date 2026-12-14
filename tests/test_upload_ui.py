import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import open3d as o3d
from streamlit.testing.v1 import AppTest

from inspector.geometry import sample_mesh, save_mesh, write_cloud
from inspector.preview import geometry_figure, mesh_arrays

APP = Path(__file__).resolve().parents[1] / "app.py"


class UploadedFile(io.BytesIO):
    def __init__(self, data, name):
        super().__init__(data)
        self.name, self.size = name, len(data)


class UploadInterfaceTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        root = Path(self.temporary.name)
        self.mesh = o3d.geometry.TriangleMesh.create_box(20, 12, 8)
        save_mesh(root / "cad.ply", self.mesh)
        write_cloud(root / "scan.ply", sample_mesh(self.mesh, 3000))
        self.scan = UploadedFile((root / "scan.ply").read_bytes(), "scan.ply")
        self.cad = UploadedFile((root / "cad.ply").read_bytes(), "cad.ply")

    def tearDown(self):
        self.temporary.cleanup()

    def run_app(self, scan=None, cad=None, app=None):
        def upload(label, **kwargs):
            return {"compare_scan": scan, "compare_cad": cad}.get(kwargs.get("key"))
        with patch("streamlit.file_uploader", side_effect=upload):
            app = (app or AppTest.from_file(str(APP), default_timeout=45)).run()
        self.assertFalse(app.exception, [e.message for e in app.exception])
        return app

    def test_uploads_required_and_presets_removed(self):
        app = self.run_app()
        self.assertTrue(app.button[0].disabled)
        self.assertEqual(len(app.radio), 0)
        self.assertFalse(any("alignment" in box.label.lower() for box in app.selectbox))
        app = self.run_app(scan=self.scan)
        self.assertTrue(app.button[0].disabled)
        self.assertGreaterEqual(len(app.get("plotly_chart")), 1)
        app = self.run_app(cad=self.cad)
        self.assertTrue(app.button[0].disabled)

    def test_both_uploads_show_previews_and_enable_comparison(self):
        app = self.run_app(self.scan, self.cad)
        self.assertFalse(app.button[0].disabled)
        self.assertGreaterEqual(len(app.get("plotly_chart")), 3)
        def upload(label, **kwargs):
            return {"compare_scan": self.scan, "compare_cad": self.cad}.get(kwargs.get("key"))
        with patch("streamlit.file_uploader", side_effect=upload):
            app.button[0].click().run(timeout=60)
        self.assertFalse(app.exception, [e.message for e in app.exception])
        self.assertEqual(len(app.metric), 4)
        self.assertEqual(app.metric[3].value, "100.0%")
        app = self.run_app(scan=self.scan, app=app)
        self.assertTrue(app.button[0].disabled)
        self.assertEqual(len(app.metric), 0, "A result from another input pair must not remain visible")

    def test_reference_preview_is_a_triangle_surface(self):
        figure = geometry_figure(surface=mesh_arrays(self.mesh))
        self.assertEqual(figure.data[0].type, "mesh3d")
        self.assertEqual(len(figure.data[0].i), 12)


if __name__ == "__main__":
    unittest.main()
