import math

from fishbot_auto_dock.detector import VDetector


def scan_v(arm=0.047, opening=0.081, noise=0.0, missing_side=False):
    """Ray-cast an open, inward V from the real laser's base-frame origin."""
    sensor = (0.1, 0.0)
    midpoint = (-0.40, 0.0)
    depth = math.sqrt(max(0, arm*arm - (opening/2)**2))
    apex = (midpoint[0] - depth, 0.0)
    left = (midpoint[0], opening/2)
    right = (midpoint[0], -opening/2)
    segments = [(left, apex)]
    if not missing_side:
        segments.append((apex, right))
    points = []
    for i in range(720):
        angle = -math.pi + i * 2*math.pi/720
        ray = (math.cos(angle), math.sin(angle))
        intersections = []
        for a, b in segments:
            v = (b[0]-a[0], b[1]-a[1])
            denominator = ray[0]*v[1] - ray[1]*v[0]
            if abs(denominator) < 1e-9:
                continue
            delta = (a[0]-sensor[0], a[1]-sensor[1])
            t = (delta[0]*v[1] - delta[1]*v[0]) / denominator
            u = (delta[0]*ray[1] - delta[1]*ray[0]) / denominator
            if t > 0 and 0 <= u <= 1:
                intersections.append(t)
        if intersections:
            distance = min(intersections) + noise*math.sin(i*19)
            points.append((sensor[0]+distance*ray[0], sensor[1]+distance*ray[1]))
        else:
            points.append(None)
    return points


def test_correct_v_and_noise():
    detector = VDetector()
    for noise in (0.0, 0.001):
        result = detector.detect(scan_v(noise=noise))
        assert result is not None
        assert abs(result.x + 0.40) < 0.015
        assert abs(result.y) < 0.015
        assert abs(abs(result.yaw) - math.pi) < 0.2
    # The current driver can emit up to 450 beams; the landmark crosses its seam.
    full_scan = scan_v()
    scan_450 = [full_scan[round(i * 719 / 449)] for i in range(450)]
    assert detector.detect(scan_450) is not None


def test_missing_arm_and_wrong_size():
    detector = VDetector()
    assert detector.detect(scan_v(missing_side=True)) is None
    assert detector.detect(scan_v(arm=0.08, opening=0.14)) is None


def test_flat_wall_is_not_concave_v():
    points = []
    for i in range(720):
        angle = -math.pi + i * 2*math.pi/720
        direction = (math.cos(angle), math.sin(angle))
        if direction[0] >= 0:
            points.append(None)
            continue
        distance = (-0.4 - 0.1) / direction[0]
        y = distance * direction[1]
        points.append((-0.4, y) if abs(y) < 0.05 else None)
    assert VDetector().detect(points) is None


def test_off_center_recess_with_separate_wall_cluster():
    """A V near base x=-0.10 must survive the ROI despite nearby wall scans."""
    midpoint = (-0.102, -0.084)
    yaw = -2.65
    axis = (math.cos(yaw), math.sin(yaw))
    lateral = (-axis[1], axis[0])
    depth = math.sqrt(0.047**2 - (0.081/2)**2)
    apex = (midpoint[0] + depth*axis[0], midpoint[1] + depth*axis[1])
    lip1 = (midpoint[0] + .0405*lateral[0], midpoint[1] + .0405*lateral[1])
    lip2 = (midpoint[0] - .0405*lateral[0], midpoint[1] - .0405*lateral[1])
    # One lip is partly hidden, as in the recorded scan.
    lip2 = tuple(apex[k] + (lip2[k] - apex[k]) * .90 for k in range(2))
    points = [(-.2 - i*.002, .08 + i*.003) for i in range(20)] + [None]
    points += [tuple(lip1[k] + (apex[k]-lip1[k])*i/10 for k in range(2))
               for i in range(11)]
    points += [tuple(apex[k] + (lip2[k]-apex[k])*i/10 for k in range(2))
               for i in range(1, 11)]
    result = VDetector().detect(points)
    assert result is not None
    assert abs(result.x - midpoint[0]) < .005
    assert abs(result.y - midpoint[1]) < .005
    assert abs(result.yaw - yaw) < .03
