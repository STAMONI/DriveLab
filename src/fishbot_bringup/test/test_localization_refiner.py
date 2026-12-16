"""Check that automatic AMCL updates are bounded and need live scans."""

from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import patch

from fishbot_bringup.localization_refiner import LocalizationRefiner


class Harness:
    arm = LocalizationRefiner.arm
    initial_pose = LocalizationRefiner.initial_pose
    amcl_pose = LocalizationRefiner.amcl_pose
    tick = LocalizationRefiner.tick

    def __init__(self):
        self.limit = 3
        self.duration = 10.0
        self.interval = 1.0
        self.deadline = None
        self.next_update = 0.0
        self.updates = 0
        self.pending = None
        self.pending_at = 0.0
        self.scan_at = None
        self.scan_stamp = None
        self.request_scan_stamp = None
        self.seen_pose = False
        self.calls = []
        self.removed = []
        self.client = SimpleNamespace(
            service_is_ready=lambda: True,
            call_async=self.request,
            remove_pending_request=self.removed.append)

    def request(self, _request):
        future = Future()
        self.calls.append(future)
        return future

    def get_logger(self):
        return SimpleNamespace(info=lambda _: None, warning=lambda _: None)

    def fresh_scan(self, now, stamp):
        self.scan_at = now
        self.scan_stamp = stamp


def test_no_requests_before_initialization_or_without_live_scans():
    h = Harness()
    with patch('fishbot_bringup.localization_refiner.time.monotonic', return_value=0):
        h.tick()
        h.amcl_pose(None)
    with patch('fishbot_bringup.localization_refiner.time.monotonic', return_value=2):
        h.tick()
        h.fresh_scan(0, (0, 0))
        h.tick()
    assert not h.calls


def test_burst_is_bounded_and_requires_new_scans():
    h = Harness()
    with patch('fishbot_bringup.localization_refiner.time.monotonic', return_value=0):
        h.amcl_pose(None)
    for now in (1, 2, 3):
        with patch('fishbot_bringup.localization_refiner.time.monotonic', return_value=now):
            h.fresh_scan(now, (now, 0))
            h.tick()
            h.calls[-1].set_result(SimpleNamespace())
            h.tick()
    assert len(h.calls) == 3
    assert h.deadline is None
    with patch('fishbot_bringup.localization_refiner.time.monotonic', return_value=4):
        h.amcl_pose(None)
        h.fresh_scan(4, (4, 0))
        h.tick()
    assert len(h.calls) == 3  # AMCL's own updates must not re-arm the burst.


def test_inflight_timeout_and_frozen_scan_do_not_flood_service():
    h = Harness()
    with patch('fishbot_bringup.localization_refiner.time.monotonic', return_value=0):
        h.arm()
    with patch('fishbot_bringup.localization_refiner.time.monotonic', return_value=1):
        h.fresh_scan(1, (1, 0))
        h.tick()
    for now in (2, 3, 4):
        with patch('fishbot_bringup.localization_refiner.time.monotonic', return_value=now):
            h.fresh_scan(now, (1, 0))
            h.tick()
    assert len(h.calls) == 1
    assert h.removed == h.calls
    with patch('fishbot_bringup.localization_refiner.time.monotonic', return_value=11):
        h.tick()
    assert h.deadline is None


def test_new_initial_pose_rearms_and_service_unavailable_is_bounded():
    h = Harness()
    h.client.service_is_ready = lambda: False
    with patch('fishbot_bringup.localization_refiner.time.monotonic', return_value=0):
        h.initial_pose(SimpleNamespace(header=SimpleNamespace(frame_id='odom')))
        assert h.deadline is None
        h.initial_pose(SimpleNamespace(header=SimpleNamespace(frame_id='map')))
    with patch('fishbot_bringup.localization_refiner.time.monotonic', return_value=11):
        h.tick()
        assert h.deadline is None
        h.initial_pose(SimpleNamespace(header=SimpleNamespace(frame_id='map')))
        assert h.deadline == 21
    assert not h.calls
