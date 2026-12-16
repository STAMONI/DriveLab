"""Geometry-only detection of a shallow, inward V in ordered laser points."""

from dataclasses import dataclass
import math

import numpy as np


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class Detection:
    # Base-frame origin is the opening midpoint; +x points into the recess.
    x: float
    y: float
    yaw: float
    apex: tuple
    left: tuple
    right: tuple
    rms: float


class VDetector:
    def __init__(self, arm=0.047, opening=0.081, roi=(-0.90, 0.0, 0.35),
                 gap=0.025, line_error=0.005, arm_tol=0.012,
                 opening_tol=0.012, depth_tol=0.008, min_arm_points=3):
        if arm <= opening / 2 or min_arm_points < 3:
            raise ValueError('Invalid V geometry or point count')
        self.arm = arm
        self.opening = opening
        self.roi = roi
        self.gap = gap
        self.line_error = line_error
        self.arm_tol = arm_tol
        self.opening_tol = opening_tol
        self.depth_tol = depth_tol
        self.min_arm_points = min_arm_points

    @staticmethod
    def _fit(points):
        center = points.mean(axis=0)
        _, _, axes = np.linalg.svd(points - center, full_matrices=False)
        direction = axes[0]
        return center, direction

    @staticmethod
    def _cross(a, b):
        return a[0] * b[1] - a[1] * b[0]

    def _candidate(self, first, second, laser_origin):
        c1, d1 = self._fit(first)
        c2, d2 = self._fit(second)
        denominator = self._cross(d1, d2)
        if abs(denominator) < 0.30:
            return None
        apex = c1 + d1 * (self._cross(c2 - c1, d2) / denominator)
        # Use observed far ends, rather than assuming the nominal opening.
        if np.dot(d1, first.mean(axis=0) - apex) < 0:
            d1 = -d1
        if np.dot(d2, second.mean(axis=0) - apex) < 0:
            d2 = -d2
        p1 = np.dot(first - apex, d1)
        p2 = np.dot(second - apex, d2)
        if (np.min(p1) < -self.line_error * 2 or
                np.min(p2) < -self.line_error * 2):
            return None
        length1, length2 = float(np.max(p1)), float(np.max(p2))
        if (abs(length1 - self.arm) > self.arm_tol or
                abs(length2 - self.arm) > self.arm_tol):
            return None
        end1 = apex + d1 * length1
        end2 = apex + d2 * length2
        width = float(np.linalg.norm(end1 - end2))
        midpoint = (end1 + end2) / 2
        into = apex - midpoint
        depth = float(np.linalg.norm(into))
        expected_depth = math.sqrt(self.arm ** 2 - (self.opening / 2) ** 2)
        if (abs(width - self.opening) > self.opening_tol or
                abs(depth - expected_depth) > self.depth_tol or
                depth < 1e-6):
            return None
        # A concave recess has its vertex farther from the laser than its lip.
        if np.linalg.norm(apex - laser_origin) <= np.linalg.norm(midpoint - laser_origin) + 0.004:
            return None
        # The shallow depth amplifies endpoint noise. The fitted-arm bisector
        # gives a much steadier orientation than apex minus opening midpoint.
        bisector = -(d1 + d2)
        bisector_length = float(np.linalg.norm(bisector))
        if bisector_length < 1e-6:
            return None
        axis = bisector / bisector_length
        # Rear-facing recess: the vertex points toward base_link negative x.
        if axis[0] > -0.5:
            return None
        e1 = np.abs((first[:, 0] - c1[0]) * d1[1] -
                    (first[:, 1] - c1[1]) * d1[0])
        e2 = np.abs((second[:, 0] - c2[0]) * d2[1] -
                    (second[:, 1] - c2[1]) * d2[0])
        rms = math.sqrt(float((np.sum(e1 ** 2) + np.sum(e2 ** 2)) /
                              (len(first) + len(second))))
        if rms > self.line_error:
            return None
        score = (rms + abs(length1 - self.arm) + abs(length2 - self.arm) +
                 abs(width - self.opening) + abs(depth - expected_depth))
        return score, Detection(
            float(midpoint[0]), float(midpoint[1]),
            math.atan2(axis[1], axis[0]), tuple(apex), tuple(end1),
            tuple(end2), rms)

    def detect(self, ordered_points, laser_origin=(0.1, 0.0), previous=None):
        """Input contains base-frame (x,y) or None for each original scan beam."""
        clusters = []
        current = []
        min_x, max_x, abs_y = self.roi
        for point in ordered_points:
            valid = point is not None and all(math.isfinite(v) for v in point)
            if valid:
                x, y = point
                valid = min_x <= x <= max_x and abs(y) <= abs_y
            if not valid or (current and np.linalg.norm(np.asarray(point) - current[-1]) > self.gap):
                if len(current) >= self.min_arm_points:
                    clusters.append(np.asarray(current, dtype=float))
                current = []
            if valid:
                current.append(point)
        if len(current) >= self.min_arm_points:
            clusters.append(np.asarray(current, dtype=float))
        # A rear landmark commonly straddles the -pi/+pi LaserScan seam.
        if (len(clusters) >= 2 and ordered_points[0] is not None and
                ordered_points[-1] is not None and
                np.linalg.norm(clusters[-1][-1] - clusters[0][0]) <= self.gap):
            merged = np.concatenate((clusters[-1], clusters[0]))
            clusters = clusters[1:-1] + [merged]
        best = None
        for cluster in clusters:
            if len(cluster) < self.min_arm_points * 2:
                continue
            for split in range(self.min_arm_points, len(cluster) - self.min_arm_points + 1):
                candidate = self._candidate(cluster[:split], cluster[split:],
                                            np.asarray(laser_origin))
                if candidate:
                    score = candidate[0]
                    if previous is not None:
                        detection = candidate[1]
                        displacement = math.hypot(detection.x - previous.x,
                                                  detection.y - previous.y)
                        angle_change = abs(wrap(detection.yaw - previous.yaw))
                        # Prefer the same physical recess when several splits
                        # have similarly good single-scan geometry fits.
                        score += 0.5 * displacement + 0.02 * angle_change
                    if best is None or score < best[0]:
                        best = score, candidate[1]
        return best[1] if best else None
