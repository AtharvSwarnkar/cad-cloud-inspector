import itertools
import numpy as np
import open3d as o3d
from .geometry import positive

ALGORITHM_VERSION = "guarded-auto-v1"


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


def align(source, target, voxel_mm=1.0, method="auto", initial=None):
    """Scale-aware rigid alignment; refinement may never degrade the retained pose.

    The app always uses auto. Legacy none/icp remain for scripted datum workflows.
    A fixed fine-resolution scoring cloud is used at EVERY stage, so a coarse
    ICP fit cannot replace a better identity/initial pose or hide divergence.
    """
    positive(voxel_mm, "Alignment voxel size")
    if method not in {"auto", "global", "none", "icp"}:
        raise ValueError("Unknown registration mode")
    o3d.utility.random.seed(42)
    registration = o3d.pipelines.registration
    a_points, b_points = np.asarray(source.points), np.asarray(target.points)
    scale = min(float(np.linalg.norm(np.ptp(a_points, axis=0))),
                float(np.linalg.norm(np.ptp(b_points, axis=0))))
    effective = min(float(voxel_mm), scale / 80)
    if effective <= 1e-12:
        raise ValueError("Geometry has insufficient extent for alignment")
    for _ in range(8):
        coarse_source = source.voxel_down_sample(effective * 2)
        coarse_target = target.voxel_down_sample(effective * 2)
        if min(len(coarse_source.points), len(coarse_target.points)) >= 32:
            break
        effective /= 2
    if min(len(coarse_source.points), len(coarse_target.points)) < 16:
        raise ValueError("Too little distinct geometry for registration")
    rng = np.random.default_rng(42)
    indices = rng.choice(len(a_points), min(5000, len(a_points)), replace=False)
    scoring_points = a_points[indices]
    spacing = np.asarray(target.compute_nearest_neighbor_distance())
    spacing = spacing[spacing > 0]
    sampling_spacing = float(np.median(spacing)) if len(spacing) else effective / 4
    cap = max(effective * 4, sampling_spacing * 4)

    def score(matrix):
        try:
            matrix = validate_transform(matrix)
        except ValueError:
            return float("inf"), None
        transformed = scoring_points @ matrix[:3, :3].T + matrix[:3, 3]
        cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(transformed))
        distance = np.asarray(cloud.compute_point_cloud_distance(target))
        if not np.isfinite(distance).all():
            return float("inf"), None
        return float(np.mean(np.minimum(distance / cap, 1) ** 2)), distance

    transform = validate_transform(initial) if initial is not None else np.eye(4)
    best_loss, initial_distances = score(transform)
    initial_loss = best_loss
    accepted = rejected = 0

    def consider(candidate):
        nonlocal transform, best_loss, accepted, rejected
        loss, _ = score(candidate)
        if loss < best_loss - max(1e-14, best_loss * 1e-6):
            transform = np.array(candidate, copy=True)
            best_loss = loss
            accepted += 1
            return True
        rejected += 1
        return False

    threshold = effective * 4
    already_close = initial_distances is not None and np.quantile(initial_distances, .9) <= max(effective * .75, sampling_spacing * 3)
    if method in {"auto", "global"} and initial is None and not already_close:
        candidates = [np.eye(4), *pca_candidates(coarse_source, coarse_target)]
        centroid = np.eye(4)
        centroid[:3, 3] = coarse_target.get_center() - coarse_source.get_center()
        candidates.append(centroid)
        for cloud in (coarse_source, coarse_target):
            cloud.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=effective * 5, max_nn=40))
        a = registration.compute_fpfh_feature(coarse_source, o3d.geometry.KDTreeSearchParamHybrid(radius=effective * 10, max_nn=100))
        b = registration.compute_fpfh_feature(coarse_target, o3d.geometry.KDTreeSearchParamHybrid(radius=effective * 10, max_nn=100))
        feature = registration.registration_ransac_based_on_feature_matching(
            coarse_source, coarse_target, a, b, True, threshold,
            registration.TransformationEstimationPointToPoint(False), 3,
            [registration.CorrespondenceCheckerBasedOnEdgeLength(.9),
             registration.CorrespondenceCheckerBasedOnDistance(threshold)],
            registration.RANSACConvergenceCriteria(30000, .999))
        candidates.append(feature.transformation)
        for candidate in candidates:
            consider(candidate)
            fit = registration.registration_icp(coarse_source, coarse_target, threshold, candidate,
                registration.TransformationEstimationPointToPoint(False),
                registration.ICPConvergenceCriteria(max_iteration=30))
            consider(fit.transformation)
    if method != "none":
        for factor in (4., 2., 1.):
            size = effective * factor
            a, b = source.voxel_down_sample(size), target.voxel_down_sample(size)
            if min(len(a.points), len(b.points)) < 16:
                continue
            for cloud in (a, b):
                cloud.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=size * 3, max_nn=40))
            # Evaluate both refinements against the same original scoring points.
            # Point-to-point is a stable fallback for thin or symmetric parts.
            starting_pose = transform.copy()
            estimators = [registration.TransformationEstimationPointToPlane(registration.TukeyLoss(k=size * 2)),
                          registration.TransformationEstimationPointToPoint(False)]
            for estimator in estimators:
                try:
                    fit = registration.registration_icp(a, b, size * 2.5, starting_pose, estimator,
                        registration.ICPConvergenceCriteria(max_iteration=60))
                    consider(fit.transformation)
                except RuntimeError:
                    rejected += 1
    transform = validate_transform(transform)
    _, final_distances = score(transform)
    inliers = final_distances <= max(effective * 2.5, sampling_spacing * 3)
    fitness = float(np.mean(inliers))
    rmse = float(np.sqrt(np.mean(final_distances[inliers] ** 2))) if inliers.any() else None
    return transform, {"algorithm_version": ALGORITHM_VERSION,
        "method": "automatic" if method in {"auto", "global"} else method,
        "fitness": fitness, "inlier_rmse_mm": rmse,
        "correspondence_threshold_mm": max(effective * 2.5, sampling_spacing * 3),
        "requested_voxel_mm": float(voxel_mm), "effective_voxel_mm": effective,
        "geometry_diagonal_mm": scale, "reference_sampling_spacing_mm": sampling_spacing,
        "initial_pose_loss": initial_loss, "retained_pose_loss": best_loss,
        "accepted_pose_updates": accepted, "rejected_pose_updates": rejected,
        "initial_pose_already_close": bool(already_close),
        "rigid_only": True, "initial_transform_supplied": initial is not None}
