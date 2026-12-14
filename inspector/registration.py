import itertools
import numpy as np
import open3d as o3d
from .geometry import positive


def validate_transform(value):
    matrix = np.asarray(value, dtype=float)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError("Initial transform must be a finite 4 x 4 matrix")
    if not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-6):
        raise ValueError("Invalid homogeneous transform last row")
    rotation = matrix[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5) or not np.isclose(np.linalg.det(rotation), 1, atol=1e-5):
        raise ValueError("Only rigid transforms are allowed; scale and reflection are not fitted")
    return matrix


def pca_candidates(source, target):
    a, b = np.asarray(source.points), np.asarray(target.points)
    ca, cb = a.mean(0), b.mean(0)
    _, va = np.linalg.eigh(np.cov(a.T))
    _, vb = np.linalg.eigh(np.cov(b.T))
    for order in itertools.permutations(range(3)):
        for signs in itertools.product([-1, 1], repeat=3):
            rotation = vb[:, order] @ np.diag(signs) @ va.T
            if np.linalg.det(rotation) < 0:
                continue
            matrix = np.eye(4)
            matrix[:3, :3] = rotation
            matrix[:3, 3] = cb - rotation @ ca
            yield matrix


def align(source, target, voxel_mm=1.0, method="global", initial=None):
    positive(voxel_mm, "Alignment voxel size")
    if method not in {"none", "icp", "global"}:
        raise ValueError("Alignment must be none, icp or global")
    o3d.utility.random.seed(42)
    registration = o3d.pipelines.registration
    coarse_source = source.voxel_down_sample(voxel_mm * 2)
    coarse_target = target.voxel_down_sample(voxel_mm * 2)
    if min(len(coarse_source.points), len(coarse_target.points)) < 16:
        raise ValueError("Alignment voxel size is too large for this geometry")
    threshold = voxel_mm * 4
    transform = validate_transform(initial) if initial is not None else np.eye(4)
    if method == "global" and initial is None:
        candidates = [np.eye(4), *pca_candidates(coarse_source, coarse_target)]
        centroid = np.eye(4)
        centroid[:3, 3] = coarse_target.get_center() - coarse_source.get_center()
        candidates.append(centroid)
        # Feature matching gives an additional initialization for partial scans.
        for cloud in (coarse_source, coarse_target):
            cloud.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel_mm * 5, max_nn=40))
        a = registration.compute_fpfh_feature(coarse_source, o3d.geometry.KDTreeSearchParamHybrid(radius=voxel_mm * 10, max_nn=100))
        b = registration.compute_fpfh_feature(coarse_target, o3d.geometry.KDTreeSearchParamHybrid(radius=voxel_mm * 10, max_nn=100))
        feature = registration.registration_ransac_based_on_feature_matching(
            coarse_source, coarse_target, a, b, True, threshold,
            registration.TransformationEstimationPointToPoint(False), 3,
            [registration.CorrespondenceCheckerBasedOnEdgeLength(0.9),
             registration.CorrespondenceCheckerBasedOnDistance(threshold)],
            registration.RANSACConvergenceCriteria(30000, 0.999))
        candidates.append(feature.transformation)
        best_score = (-1, -np.inf)
        for candidate in candidates:
            fit = registration.registration_icp(coarse_source, coarse_target, threshold, candidate,
                    registration.TransformationEstimationPointToPoint(False),
                    registration.ICPConvergenceCriteria(max_iteration=30))
            score = (fit.fitness, -fit.inlier_rmse)
            if score > best_score:
                best_score, transform = score, fit.transformation
    if method != "none":
        for factor in (4.0, 2.0, 1.0):
            size = voxel_mm * factor
            a, b = source.voxel_down_sample(size), target.voxel_down_sample(size)
            for cloud in (a, b):
                cloud.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=size * 3, max_nn=40))
            estimator = registration.TransformationEstimationPointToPlane(registration.TukeyLoss(k=size * 2))
            fit = registration.registration_icp(a, b, size * 2.5, transform, estimator,
                                               registration.ICPConvergenceCriteria(max_iteration=60))
            transform = fit.transformation
    transform = validate_transform(transform)
    evaluation = registration.evaluate_registration(source.voxel_down_sample(voxel_mm),
                       target.voxel_down_sample(voxel_mm), voxel_mm * 2.5, transform)
    return transform, {"method": method, "fitness": float(evaluation.fitness),
                       "inlier_rmse_mm": float(evaluation.inlier_rmse),
                       "correspondence_threshold_mm": voxel_mm * 2.5,
                       "rigid_only": True, "initial_transform_supplied": initial is not None}
