import math
import random
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2


LineModel = Tuple[float, float, float]


def line_from_points(p1: np.ndarray, p2: np.ndarray) -> Optional[LineModel]:
    dx = p2[0] - p1[0]
    dy = p2[1] - p1[1]
    if abs(dx) < 1e-9 and abs(dy) < 1e-9:
        return None
    a = dy
    b = -dx
    norm = math.hypot(a, b)
    a /= norm
    b /= norm
    c = -(a * p1[0] + b * p1[1])
    return (a, b, c)


def line_distance(points: np.ndarray, line: LineModel) -> np.ndarray:
    a, b, c = line
    return np.abs(a * points[:, 0] + b * points[:, 1] + c)


def intersect_lines(l1: LineModel, l2: LineModel) -> Optional[np.ndarray]:
    a1, b1, c1 = l1
    a2, b2, c2 = l2
    det = a1 * b2 - a2 * b1
    if abs(det) < 1e-8:
        return None
    x = (b1 * c2 - b2 * c1) / det
    y = (c1 * a2 - c2 * a1) / det
    return np.array([x, y], dtype=np.float64)


def line_direction(line: LineModel) -> np.ndarray:
    a, b, _ = line
    return np.array([-b, a], dtype=np.float64)


def angle_between_dirs(d1: np.ndarray, d2: np.ndarray) -> float:
    d1n = d1 / np.linalg.norm(d1)
    d2n = d2 / np.linalg.norm(d2)
    cosv = float(np.clip(np.dot(d1n, d2n), -1.0, 1.0))
    return math.degrees(math.acos(cosv))


def ransac_line(
    points: np.ndarray,
    threshold: float,
    min_inliers: int,
    iterations: int,
) -> Tuple[Optional[LineModel], np.ndarray]:
    if points.shape[0] < 2:
        return None, np.array([], dtype=np.int64)

    best_line = None
    best_inliers = np.array([], dtype=np.int64)
    n = points.shape[0]

    for _ in range(iterations):
        i1, i2 = random.sample(range(n), 2)
        model = line_from_points(points[i1], points[i2])
        if model is None:
            continue
        d = line_distance(points, model)
        inliers = np.where(d < threshold)[0]
        if inliers.size > best_inliers.size:
            best_line = model
            best_inliers = inliers

    if best_line is None or best_inliers.size < min_inliers:
        return None, np.array([], dtype=np.int64)

    inlier_points = points[best_inliers]
    centroid = np.mean(inlier_points, axis=0)
    centered = inlier_points - centroid
    cov = centered.T @ centered
    eigvals, eigvecs = np.linalg.eigh(cov)
    direction = eigvecs[:, np.argmax(eigvals)]
    normal = np.array([direction[1], -direction[0]], dtype=np.float64)
    normal /= np.linalg.norm(normal)
    c = -float(np.dot(normal, centroid))
    refined = (float(normal[0]), float(normal[1]), c)
    return refined, best_inliers


class ChargerDetector(Node):
    def __init__(self) -> None:
        super().__init__("charger_detector")

        self.declare_parameter("input_scan_topic", "/scan")
        self.declare_parameter("input_cloud_topic", "")
        self.declare_parameter("output_pose_topic", "/charger_pose")
        self.declare_parameter("output_shape_topic", "/charger_shape_cloud")
        self.declare_parameter("frame_id", "laser_link")
        self.declare_parameter("target_angle_deg", 120.0)
        self.declare_parameter("target_side_length", 0.045)
        self.declare_parameter("angle_tolerance_deg", 18.0)
        self.declare_parameter("length_tolerance", 0.03)
        self.declare_parameter("range_min", 0.05)
        self.declare_parameter("range_max", 2.0)
        self.declare_parameter("roi_min_x", 0.08)
        self.declare_parameter("roi_max_x", 0.50)
        self.declare_parameter("roi_abs_y", 0.20)
        self.declare_parameter("expected_x", 0.20)
        self.declare_parameter("expected_y", 0.00)
        self.declare_parameter("position_prior_weight", 0.0)
        self.declare_parameter("scan_front_fov_deg", 180.0)
        self.declare_parameter("scan_range_jump", 0.04)
        self.declare_parameter("face_to_lidar_min_cos", 0.0)
        self.declare_parameter("cluster_gap", 0.02)
        self.declare_parameter("min_cluster_points", 4)
        self.declare_parameter("ransac_threshold", 0.008)
        self.declare_parameter("ransac_min_inliers", 4)
        self.declare_parameter("ransac_iterations", 160)

        input_scan_topic = str(self.get_parameter("input_scan_topic").value)
        input_cloud_topic = str(self.get_parameter("input_cloud_topic").value)
        output_pose_topic = str(self.get_parameter("output_pose_topic").value)
        output_shape_topic = str(self.get_parameter("output_shape_topic").value)

        self.scan_sub = self.create_subscription(
            LaserScan,
            input_scan_topic,
            self.scan_callback,
            10,
        )
        self.cloud_sub = None
        if input_cloud_topic and input_cloud_topic != input_scan_topic:
            self.cloud_sub = self.create_subscription(
                PointCloud2,
                input_cloud_topic,
                self.cloud_callback,
                10,
            )
        self.pose_pub = self.create_publisher(PoseStamped, output_pose_topic, 10)
        self.shape_pub = self.create_publisher(PointCloud2, output_shape_topic, 10)

        self.get_logger().info(
            f"charger_detector started. scan={input_scan_topic}, cloud={input_cloud_topic or 'disabled'}, "
            f"publish={output_pose_topic}, frame=laser_link"
        )

    def scan_callback(self, msg: LaserScan) -> None:
        clusters = self.extract_clusters_from_scan(msg)
        if not clusters:
            return
        candidate = self.evaluate_clusters(clusters)
        if candidate is not None:
            self.publish_candidate(msg.header.stamp, candidate)

    def cloud_callback(self, msg: PointCloud2) -> None:
        xy = self.extract_xy_from_cloud(msg)
        self.process_points(msg.header.stamp, xy)

    def process_points(self, stamp, xy: np.ndarray) -> None:
        if xy.shape[0] < 6:
            return

        candidate = self.detect_charger(xy)
        if candidate is None:
            return

        self.publish_candidate(stamp, candidate)

    def publish_candidate(
        self,
        stamp,
        candidate: Tuple[np.ndarray, float, np.ndarray, np.ndarray],
    ) -> None:
        vertex, yaw, p1, p2 = candidate

        frame_id = str(self.get_parameter("frame_id").value)

        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = frame_id
        pose.pose.position.x = float(vertex[0])
        pose.pose.position.y = float(vertex[1])
        pose.pose.position.z = 0.0
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.pose_pub.publish(pose)

        shape_header = pose.header
        shape_points = [
            [float(vertex[0]), float(vertex[1]), 0.0],
            [float(p1[0]), float(p1[1]), 0.0],
            [float(p2[0]), float(p2[1]), 0.0],
        ]
        shape_cloud = point_cloud2.create_cloud_xyz32(shape_header, shape_points)
        self.shape_pub.publish(shape_cloud)

    def extract_clusters_from_scan(self, msg: LaserScan) -> List[np.ndarray]:
        range_min = float(self.get_parameter("range_min").value)
        range_max = float(self.get_parameter("range_max").value)
        roi_min_x = float(self.get_parameter("roi_min_x").value)
        roi_max_x = float(self.get_parameter("roi_max_x").value)
        roi_abs_y = float(self.get_parameter("roi_abs_y").value)
        range_jump = float(self.get_parameter("scan_range_jump").value)
        min_cluster_points = int(self.get_parameter("min_cluster_points").value)

        clusters: List[np.ndarray] = []
        current: List[List[float]] = []
        prev_index = -2
        prev_range = 0.0

        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r):
                if len(current) >= min_cluster_points:
                    clusters.append(np.asarray(current, dtype=np.float64))
                current = []
                prev_index = -2
                continue

            if r < range_min or r > range_max:
                if len(current) >= min_cluster_points:
                    clusters.append(np.asarray(current, dtype=np.float64))
                current = []
                prev_index = -2
                continue

            angle = msg.angle_min + i * msg.angle_increment
            x = r * math.cos(angle)
            y = r * math.sin(angle)
            if x < roi_min_x or x > roi_max_x or abs(y) > roi_abs_y:
                if len(current) >= min_cluster_points:
                    clusters.append(np.asarray(current, dtype=np.float64))
                current = []
                prev_index = -2
                continue

            if i != prev_index + 1 or abs(r - prev_range) > range_jump:
                if len(current) >= min_cluster_points:
                    clusters.append(np.asarray(current, dtype=np.float64))
                current = [[x, y]]
            else:
                current.append([x, y])
            prev_index = i
            prev_range = r

        if len(current) >= min_cluster_points:
            clusters.append(np.asarray(current, dtype=np.float64))
        return clusters

    def extract_xy_from_scan(self, msg: LaserScan) -> np.ndarray:
        range_min = float(self.get_parameter("range_min").value)
        range_max = float(self.get_parameter("range_max").value)
        points = []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r):
                continue
            if r < range_min or r > range_max:
                continue
            angle = msg.angle_min + i * msg.angle_increment
            x = r * math.cos(angle)
            y = r * math.sin(angle)
            points.append([x, y])
        if not points:
            return np.zeros((0, 2), dtype=np.float64)
        return np.asarray(points, dtype=np.float64)

    def extract_xy_from_cloud(self, msg: PointCloud2) -> np.ndarray:
        range_min = float(self.get_parameter("range_min").value)
        range_max = float(self.get_parameter("range_max").value)
        points = []
        for p in point_cloud2.read_points(
            msg,
            field_names=("x", "y"),
            skip_nans=True,
        ):
            x, y = p
            r = math.hypot(x, y)
            if range_min <= r <= range_max:
                points.append([x, y])
        if not points:
            return np.zeros((0, 2), dtype=np.float64)
        return np.asarray(points, dtype=np.float64)

    def split_clusters(self, points: np.ndarray) -> List[np.ndarray]:
        cluster_gap = float(self.get_parameter("cluster_gap").value)
        min_cluster_points = int(self.get_parameter("min_cluster_points").value)
        angles = np.arctan2(points[:, 1], points[:, 0])
        order = np.argsort(angles)
        ordered = points[order]

        clusters: List[np.ndarray] = []
        start = 0
        for i in range(1, ordered.shape[0]):
            if np.linalg.norm(ordered[i] - ordered[i - 1]) > cluster_gap:
                seg = ordered[start:i]
                if seg.shape[0] >= min_cluster_points:
                    clusters.append(seg)
                start = i
        tail = ordered[start:]
        if tail.shape[0] >= min_cluster_points:
            clusters.append(tail)
        return clusters

    def estimate_side_length(
        self, vertex: np.ndarray, direction: np.ndarray, points: np.ndarray
    ) -> float:
        d = direction / np.linalg.norm(direction)
        t = (points - vertex) @ d
        t_neg = (points - vertex) @ (-d)
        if np.count_nonzero(t > 0.0) < np.count_nonzero(t_neg > 0.0):
            d = -d
            t = t_neg
        positive = t[t > 0.0]
        if positive.size == 0:
            return 0.0
        return float(np.percentile(positive, 90))

    def detect_charger(
        self, points: np.ndarray
    ) -> Optional[Tuple[np.ndarray, float, np.ndarray, np.ndarray]]:
        roi_min_x = float(self.get_parameter("roi_min_x").value)
        roi_max_x = float(self.get_parameter("roi_max_x").value)
        roi_abs_y = float(self.get_parameter("roi_abs_y").value)
        roi_mask = (
            (points[:, 0] >= roi_min_x)
            & (points[:, 0] <= roi_max_x)
            & (np.abs(points[:, 1]) <= roi_abs_y)
        )
        points = points[roi_mask]
        if points.shape[0] < 10:
            return None

        clusters = self.split_clusters(points)
        if not clusters:
            return None

        return self.evaluate_clusters(clusters)

    def evaluate_clusters(
        self, clusters: List[np.ndarray]
    ) -> Optional[Tuple[np.ndarray, float, np.ndarray, np.ndarray]]:

        target_angle = float(self.get_parameter("target_angle_deg").value)
        target_len = float(self.get_parameter("target_side_length").value)
        angle_tol = float(self.get_parameter("angle_tolerance_deg").value)
        len_tol = float(self.get_parameter("length_tolerance").value)
        expected_x = float(self.get_parameter("expected_x").value)
        expected_y = float(self.get_parameter("expected_y").value)
        position_prior_weight = float(self.get_parameter("position_prior_weight").value)
        face_to_lidar_min_cos = float(self.get_parameter("face_to_lidar_min_cos").value)

        best = None
        best_score = 1e9

        # First try pairwise-line model: two separate clusters as two charger sides.
        line_candidates = []
        for cluster in clusters:
            if cluster.shape[0] < 3:
                continue
            centroid = np.mean(cluster, axis=0)
            centered = cluster - centroid
            cov = centered.T @ centered
            eigvals, eigvecs = np.linalg.eigh(cov)
            d = eigvecs[:, np.argmax(eigvals)]
            n = np.array([d[1], -d[0]], dtype=np.float64)
            n /= np.linalg.norm(n)
            c = -float(np.dot(n, centroid))
            line = (float(n[0]), float(n[1]), c)
            line_candidates.append((cluster, line, d))

        for i in range(len(line_candidates)):
            for j in range(i + 1, len(line_candidates)):
                pts1, line1, d1 = line_candidates[i]
                pts2, line2, d2 = line_candidates[j]
                vertex = intersect_lines(line1, line2)
                if vertex is None:
                    continue

                a = angle_between_dirs(d1, d2)
                inner_angle = 180.0 - min(a, 180.0 - a)
                if abs(inner_angle - target_angle) > angle_tol:
                    continue

                len1 = self.estimate_side_length(vertex, d1, pts1)
                len2 = self.estimate_side_length(vertex, d2, pts2)
                min_visible = target_len * 0.25
                if len1 < min_visible or len2 < min_visible:
                    continue
                if len1 > target_len + len_tol or len2 > target_len + len_tol:
                    continue

                d1n = d1 / np.linalg.norm(d1)
                d2n = d2 / np.linalg.norm(d2)
                if np.dot(np.mean(pts1, axis=0) - vertex, d1n) < 0.0:
                    d1n = -d1n
                if np.dot(np.mean(pts2, axis=0) - vertex, d2n) < 0.0:
                    d2n = -d2n

                bisector = d1n + d2n
                if np.linalg.norm(bisector) < 1e-6:
                    continue
                bisector /= np.linalg.norm(bisector)
                to_lidar = -vertex
                if np.linalg.norm(to_lidar) < 1e-6:
                    continue
                to_lidar /= np.linalg.norm(to_lidar)
                if float(np.dot(bisector, to_lidar)) < face_to_lidar_min_cos:
                    continue
                yaw = math.atan2(bisector[1], bisector[0])

                score = (
                    abs(inner_angle - target_angle) * 1.0
                    + abs(len1 - target_len) * 220.0
                    + abs(len2 - target_len) * 220.0
                    + np.linalg.norm(vertex - np.array([expected_x, expected_y]))
                    * position_prior_weight
                )
                if score < best_score:
                    p1 = vertex + d1n * target_len
                    p2 = vertex + d2n * target_len
                    best = (vertex, yaw, p1, p2)
                    best_score = score

        # Fallback: single cluster corner search.
        for cluster in clusters:
            if cluster.shape[0] < 5:
                continue
            angles = np.arctan2(cluster[:, 1], cluster[:, 0])
            order = np.argsort(angles)
            ordered = cluster[order]

            w = 1 if ordered.shape[0] < 9 else 2
            candidate_idx = -1
            candidate_angle_err = 1e9
            for i in range(w, ordered.shape[0] - w):
                vtx = ordered[i]
                va = ordered[i - w] - vtx
                vb = ordered[i + w] - vtx
                na = np.linalg.norm(va)
                nb = np.linalg.norm(vb)
                if na < 1e-4 or nb < 1e-4:
                    continue
                cosv = float(np.clip(np.dot(va, vb) / (na * nb), -1.0, 1.0))
                ang = math.degrees(math.acos(cosv))
                err = abs(ang - target_angle)
                if err < candidate_angle_err:
                    candidate_angle_err = err
                    candidate_idx = i

            if candidate_idx < 0:
                continue
            if candidate_angle_err > angle_tol:
                continue

            vertex = ordered[candidate_idx]
            if candidate_idx <= 0 or candidate_idx >= ordered.shape[0] - 1:
                continue

            p_left = ordered[0]
            p_right = ordered[-1]
            len1 = float(np.linalg.norm(p_left - vertex))
            len2 = float(np.linalg.norm(p_right - vertex))
            min_visible = target_len * 0.25
            if len1 < min_visible or len2 < min_visible:
                continue
            if len1 > target_len + len_tol or len2 > target_len + len_tol:
                continue

            d1 = p_left - vertex
            d2 = p_right - vertex
            if np.linalg.norm(d1) < 1e-4 or np.linalg.norm(d2) < 1e-4:
                continue
            d1 /= np.linalg.norm(d1)
            d2 /= np.linalg.norm(d2)

            bisector = d1 + d2
            if np.linalg.norm(bisector) < 1e-6:
                continue
            bisector /= np.linalg.norm(bisector)
            to_lidar = -vertex
            if np.linalg.norm(to_lidar) < 1e-6:
                continue
            to_lidar /= np.linalg.norm(to_lidar)
            if float(np.dot(bisector, to_lidar)) < face_to_lidar_min_cos:
                continue
            yaw = math.atan2(bisector[1], bisector[0])

            score = (
                candidate_angle_err * 1.0
                + abs(len1 - target_len) * 200.0
                + abs(len2 - target_len) * 200.0
                + np.linalg.norm(vertex - np.array([expected_x, expected_y]))
                * position_prior_weight
            )
            if score < best_score:
                p1 = p_left
                p2 = p_right
                best = (vertex, yaw, p1, p2)
                best_score = score

        return best


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ChargerDetector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
