from pathlib import Path
import numpy as np
import open3d as o3d

UNIT_MM = {"mm": 1.0, "cm": 10.0, "m": 1000.0, "in": 25.4}
CAD_FORMATS = {".step", ".stp", ".iges", ".igs"}
MESH_FORMATS = CAD_FORMATS | {".stl", ".obj", ".ply", ".off", ".gltf", ".glb"}


def positive(value, name):
    value = float(value)
    if not np.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be a finite positive value")
    return value


def cloud_from_array(points):
    points = np.asarray(points, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] < 3:
        raise ValueError("Expected an N x 3 numeric array")
    points = points[:, :3]
    points = points[np.isfinite(points).all(axis=1)]
    if len(points) < 16:
        raise ValueError("A cloud needs at least 16 finite points")
    if len(points) > 2_000_000:
        raise ValueError("Prototype limit: two million points; crop or downsample first")
    if np.linalg.norm(np.ptp(points, axis=0)) < 1e-9:
        raise ValueError("Cloud has no geometric extent")
    return o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))


def read_cloud(path, unit="mm"):
    path = Path(path)
    if unit not in UNIT_MM:
        raise ValueError("Unknown length unit")
    if path.suffix.lower() in {".npy", ".npz"}:
        array = np.load(path, allow_pickle=False)
        if isinstance(array, np.lib.npyio.NpzFile):
            with array:
                key = next((k for k in ("points", "xyz", "data") if k in array), None)
                if key is None:
                    raise ValueError("NPZ needs a points, xyz, or data array")
                points = array[key]
        else:
            points = array
    elif path.suffix.lower() in {".xyz", ".txt", ".csv"}:
        points = np.loadtxt(path, delimiter="," if path.suffix.lower() == ".csv" else None, ndmin=2)
    elif path.suffix.lower() in {".ply", ".pcd", ".pts", ".xyzn", ".xyzrgb"}:
        points = np.asarray(o3d.io.read_point_cloud(str(path)).points)
    else:
        raise ValueError("Use PLY, PCD, XYZ, TXT, CSV, NPY, NPZ, PTS, XYZN or XYZRGB")
    return cloud_from_array(np.asarray(points) * UNIT_MM[unit])


def write_cloud(path, cloud):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    points = np.asarray(cloud.points)
    if path.suffix.lower() == ".npy":
        np.save(path, points)
    elif path.suffix.lower() in {".xyz", ".csv", ".txt"}:
        np.savetxt(path, points, delimiter="," if path.suffix.lower() == ".csv" else " ")
    elif path.suffix.lower() in {".ply", ".pcd"}:
        if not o3d.io.write_point_cloud(str(path), cloud):
            raise ValueError(f"Could not write cloud: {path}")
    else:
        raise ValueError("Cloud outputs support PLY, PCD, XYZ, CSV, TXT or NPY")


def validate_mesh(mesh):
    mesh.remove_duplicated_vertices()
    mesh.remove_duplicated_triangles()
    mesh.remove_degenerate_triangles()
    mesh.remove_unreferenced_vertices()
    if len(mesh.triangles) < 1 or len(mesh.vertices) < 3:
        raise ValueError("The reference must contain a triangle surface, not just points")
    if not np.isfinite(np.asarray(mesh.vertices)).all():
        raise ValueError("Mesh contains nonfinite coordinates")
    mesh.compute_vertex_normals()
    return mesh


def _read_cad(path, deflection_mm):
    try:
        from OCP.BRep import BRep_Tool
        from OCP.BRepMesh import BRepMesh_IncrementalMesh
        from OCP.IFSelect import IFSelect_RetDone
        from OCP.Interface import Interface_Static
        from OCP.STEPControl import STEPControl_Reader
        from OCP.IGESControl import IGESControl_Reader
        from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
        from OCP.TopExp import TopExp_Explorer
        from OCP.TopLoc import TopLoc_Location
        from OCP.TopoDS import TopoDS
    except ImportError as error:
        raise ValueError("STEP/IGES support needs: pip install -r requirements-cad.txt") from error
    Interface_Static.SetCVal_s("xstep.cascade.unit", "MM")
    reader = STEPControl_Reader() if path.suffix.lower() in {".step", ".stp"} else IGESControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone:
        raise ValueError("OpenCascade could not read this CAD file")
    if reader.TransferRoots() < 1:
        raise ValueError("CAD file contains no transferable shapes")
    shape = reader.OneShape()
    BRepMesh_IncrementalMesh(shape, deflection_mm, False, 0.25, True).Perform()
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    vertices, triangles = [], []
    while explorer.More():
        face = TopoDS.Face(explorer.Current())
        location = TopLoc_Location()
        triangulation = BRep_Tool.Triangulation_s(face, location)
        if triangulation is not None:
            offset = len(vertices)
            for i in range(1, triangulation.NbNodes() + 1):
                p = triangulation.Node(i).Transformed(location.Transformation())
                vertices.append([p.X(), p.Y(), p.Z()])
            for i in range(1, triangulation.NbTriangles() + 1):
                ids = [index - 1 + offset for index in triangulation.Triangle(i).Get()]
                if face.Orientation() == TopAbs_REVERSED:
                    ids.reverse()
                triangles.append(ids)
        explorer.Next()
    return validate_mesh(o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(vertices),
                                                   o3d.utility.Vector3iVector(triangles)))


def read_mesh(path, unit="mm", deflection_mm=0.05):
    path = Path(path)
    if unit not in UNIT_MM:
        raise ValueError("Unknown mesh length unit")
    positive(deflection_mm, "CAD tessellation deflection")
    if path.suffix.lower() in CAD_FORMATS:
        return _read_cad(path, deflection_mm)
    if path.suffix.lower() not in MESH_FORMATS:
        raise ValueError("Reference formats: STEP, IGES, STL, OBJ, PLY, OFF, GLTF or GLB")
    mesh = o3d.io.read_triangle_mesh(str(path))
    mesh.scale(UNIT_MM[unit], center=(0, 0, 0))
    return validate_mesh(mesh)


def sample_mesh(mesh, count=30000, seed=42):
    if not 100 <= count <= 500000:
        raise ValueError("Choose 100–500,000 surface samples")
    o3d.utility.random.seed(seed)
    return mesh.sample_points_uniformly(number_of_points=int(count))


def surface_distances(points, mesh):
    # Preserve small deviations even when source geometry has large world coordinates.
    import copy
    center = mesh.get_center()
    local_mesh = copy.deepcopy(mesh).translate(-center)
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(local_mesh))
    local_points = np.asarray(points, dtype=np.float64) - center
    return scene.compute_distance(o3d.core.Tensor(local_points.astype(np.float32))).numpy().astype(float)


def save_mesh(path, mesh):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    mesh.compute_vertex_normals()
    if not o3d.io.write_triangle_mesh(str(path), mesh):
        raise ValueError(f"Failed to write mesh: {path}")


def reconstruct(cloud, method="ball_pivoting", voxel_mm=0.5, depth=8):
    positive(voxel_mm, "Reconstruction voxel size")
    points = cloud.voxel_down_sample(voxel_mm)
    if len(points.points) < 50:
        raise ValueError("Too few points after downsampling; reduce reconstruction voxel size")
    if len(points.points) > 150000:
        raise ValueError("Increase reconstruction voxel size to stay below 150,000 points")
    spacing = np.asarray(points.compute_nearest_neighbor_distance())
    typical = float(np.median(spacing[spacing > 0]))
    points.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=max(typical * 4, voxel_mm * 3), max_nn=40))
    centered = np.asarray(points.points) - points.get_center()
    if np.linalg.matrix_rank(centered) < 3:
        direction = np.asarray(points.normals).mean(0)
        points.orient_normals_to_align_with_direction(direction if np.linalg.norm(direction) > 1e-9 else [0, 0, 1])
    else:
        points.orient_normals_consistent_tangent_plane(min(30, len(points.points) - 1))
    if method == "ball_pivoting":
        mesh = o3d.geometry.TriangleMesh.create_from_point_cloud_ball_pivoting(
            points, o3d.utility.DoubleVector([typical * 1.5, typical * 3, typical * 5]))
    elif method == "poisson":
        if not 5 <= int(depth) <= 10:
            raise ValueError("Poisson depth must be 5–10")
        mesh, densities = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(points, depth=int(depth), n_threads=4)
        mesh.remove_vertices_by_mask(np.asarray(densities) < np.quantile(densities, 0.02))
        mesh = mesh.crop(points.get_axis_aligned_bounding_box())
    else:
        raise ValueError("Choose ball_pivoting or poisson")
    return validate_mesh(mesh)


def write_faceted_step(path, mesh, max_faces=30000):
    """Export triangular faces as a STEP shell; this is not parametric reverse engineering."""
    if len(mesh.triangles) > max_faces:
        raise ValueError(f"Faceted STEP export is limited to {max_faces:,} triangles; simplify the mesh first")
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    from OCP.BRep import BRep_Builder
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace
    from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.TopoDS import TopoDS_Shell
    from OCP.gp import gp_Pnt
    shell, builder = TopoDS_Shell(), BRep_Builder()
    builder.MakeShell(shell)
    vertices = np.asarray(mesh.vertices)
    for triangle in np.asarray(mesh.triangles):
        polygon = BRepBuilderAPI_MakePolygon()
        for point in vertices[triangle]:
            polygon.Add(gp_Pnt(*map(float, point)))
        polygon.Close()
        face = BRepBuilderAPI_MakeFace(polygon.Wire())
        if face.IsDone():
            builder.Add(shell, face.Face())
    writer = STEPControl_Writer()
    writer.Transfer(shell, STEPControl_AsIs)
    if writer.Write(str(path)) != IFSelect_RetDone:
        raise ValueError("Faceted STEP export failed")
