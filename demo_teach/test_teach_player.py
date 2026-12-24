"""Controller regression tests; no ROS node is created and no commands published."""
import json
import math
from pathlib import Path
from types import SimpleNamespace
import time
import unittest

from teach_player import TeachPlayer, apply_fixed_dock, wrap_angle


def controller(points, reverse=False):
    obj = SimpleNamespace(_seg_targets=points, _seg_i=0, _seg_reverse=reverse,
                          _active_speed=None, max_speed=.14,
                          reverse_speed=.08, lookahead=.22)
    obj._seg_index_for_pose = lambda x, y: TeachPlayer._seg_index_for_pose(obj, x, y)
    return obj


class ControllerTests(unittest.TestCase):
    def test_stationary_robot_does_not_advance_to_lookahead(self):
        obj = controller([(i * .1, 0.) for i in range(40)])
        for _ in range(200):
            TeachPlayer._pure_pursuit(obj, 0., 0., 0.)
        self.assertEqual(obj._seg_i, 0)

    def test_reverse_heads_towards_rear_target(self):
        obj = controller([(0., 0.), (-.2, 0.), (-.4, 0.)], True)
        v, w = TeachPlayer._pure_pursuit(obj, 0., 0., 0.)
        self.assertLess(v, 0.)
        self.assertAlmostEqual(w, 0.)

    def test_absent_and_stale_scan_block_motion(self):
        obj = SimpleNamespace(use_scan=True, _scan=None, _scan_at=0.)
        self.assertTrue(TeachPlayer._scan_blocked(obj))
        obj._scan = object()
        obj._scan_at = time.monotonic() - 2.
        self.assertTrue(TeachPlayer._scan_blocked(obj))

    def test_reverse_ignores_rear_wall_stop(self):
        obj = SimpleNamespace(use_scan=True, _scan_at=time.monotonic(),
                              _seg_reverse=True, laser_yaw_deg=158.,
                              laser_x=.1, collision_radius=.13,
                              _scan=SimpleNamespace(angle_increment=.01,
                              angle_min=math.radians(22.), range_min=.05,
                              ranges=[.20]))
        self.assertFalse(TeachPlayer._scan_blocked(obj, -.08, 0.))

    def test_outer_wall_does_not_block_turn_away(self):
        obj = SimpleNamespace(use_scan=True, _scan_at=time.monotonic(),
                              _seg_reverse=False, laser_yaw_deg=158.,
                              laser_x=.1, collision_radius=.13,
                              _scan=SimpleNamespace(angle_increment=.01,
                              angle_min=math.radians(-35.-158.), range_min=.05,
                              ranges=[.248]))
        self.assertFalse(TeachPlayer._scan_blocked(obj, .1, .3))
        obj._scan.angle_min = math.radians(-158.)
        self.assertTrue(TeachPlayer._scan_blocked(obj, .1, 0.))

    def test_reverse_segment_allows_parking_all_the_way_in(self):
        obj = SimpleNamespace(use_scan=True, _scan_at=time.monotonic(),
                              _seg_reverse=True, laser_yaw_deg=158.,
                              laser_x=.1, collision_radius=.13,
                              _pose=(0., 0., 0.), _seg_i=0,
                              _seg_targets=[(-.15, 0.)],
                              _scan=SimpleNamespace(angle_increment=.01,
                              angle_min=math.radians(22.), range_min=.05,
                              ranges=[.22]))
        self.assertFalse(TeachPlayer._scan_blocked(obj, -.08, 0.))

    def test_reverse_horizon_shortens_before_final_wall(self):
        obj = SimpleNamespace(use_scan=True, _scan_at=time.monotonic(),
                              _seg_reverse=True, laser_yaw_deg=158.,
                              laser_x=.1, collision_radius=.13,
                              _pose=(0., 0., 0.), _seg_i=0,
                              _seg_targets=[(-.04, 0.), (-.08, 0.), (-.12, 0.),
                                            (-.16, 0.), (-.20, 0.)],
                              _scan=SimpleNamespace(angle_increment=.01,
                              angle_min=math.radians(22.), range_min=.05,
                              ranges=[.42]))
        # 车尾后墙在 -0.32m（距终点 -0.20m 还有 0.12m，但若不缩短视野会误判为障碍）
        self.assertFalse(TeachPlayer._scan_blocked(obj, -.05, 0.))

    def test_apply_fixed_dock_replaces_tail_for_any_route(self):
        pts = [
            {'x': -1.75, 'y': -2.53, 'yaw': -2.48, 'reverse': False, 't': 0.0},
            {'x': -2.20, 'y': -2.72, 'yaw': -2.70, 'reverse': False, 't': 10.0},
            {'x': -1.90, 'y': -2.55, 'yaw': -2.63, 'reverse': True, 't': 12.0},
        ]
        out = apply_fixed_dock(pts)
        self.assertEqual(out[-1]['x'], -1.7227)
        self.assertEqual(out[-1]['y'], -2.45)
        self.assertTrue(out[-1]['reverse'])
        self.assertFalse(out[-5]['reverse'])

    def test_light_timeout_proceeds(self):
        logs = []
        obj = SimpleNamespace(_deadline=0., light_timeout=37., _state='light',
                              _stop=lambda: logs.append('stop'),
                              get_logger=lambda: SimpleNamespace(
                                  info=lambda m: logs.append(m),
                                  warning=lambda m: logs.append(m)))
        TeachPlayer._tick_light(obj, 40.)
        self.assertEqual(obj._state, 'drive')
        self.assertEqual(logs[0], 'stop')
        self.assertIn('判断为绿灯', logs[1])

    def test_recovery_rotates_without_translation(self):
        commands = []
        obj = SimpleNamespace(_pose=(0., 0., 0.), _recovery_yaw=.4,
                              _recovery_until=time.monotonic()+10,
                              _avoid_drive_until=0., _avoid_bypass_s=0.,
                              _stop=lambda: commands.append((0., 0.)),
                              _scan_blocked=lambda *args: False,
                              _publish=lambda v, w: commands.append((v, w)))
        TeachPlayer._tick_recover_turn(obj)
        self.assertEqual(len(commands), 1, '每个控制周期只能发布一次转向指令，避免零速交替制动')
        self.assertTrue(all(v == 0. for v, w in commands))
        self.assertGreater(commands[-1][1], 0.)
        self.assertLessEqual(commands[-1][1], .45)

    def test_recovery_refuses_rotation_when_footprint_blocked(self):
        actions = []
        obj = SimpleNamespace(_avoid_drive_until=0.,
                              _stop=lambda: actions.append('stop'),
                              _scan_blocked=lambda *args: True,
                              _announce=lambda key, state: actions.append((key, state)))
        TeachPlayer._tick_recover_turn(obj)
        self.assertEqual(actions, ['stop', ('obstacle', 'drive')])

    def test_avoid_obstacle_picks_clear_side(self):
        actions = []
        # 车头正前与右侧(-30deg~+10deg)有障碍，左侧(+25deg~+60deg)空旷
        inc = math.radians(5.0)
        ranges = []
        for k in range(72):
            ang_b = -math.pi + k * inc
            if math.radians(-45.0) <= ang_b <= math.radians(10.0):
                ranges.append(0.20)
            else:
                ranges.append(2.0)
        obj = SimpleNamespace(
            _seg_reverse=False, _pose=(0., 0., 0.), _seg_targets=[(1., 0.)], _seg_i=0,
            _recovery_cooldown=0., _scan_at=time.monotonic(),
            laser_yaw_deg=158., laser_x=.1, collision_radius=.13,
            _scan=SimpleNamespace(angle_min=-math.pi - math.radians(158.),
                                  angle_increment=inc, range_min=.05, ranges=ranges),
            _announce=lambda key, state: actions.append((key, state)),
            get_logger=lambda: SimpleNamespace(info=lambda _: None),
        )
        obj._direction_clear = lambda off, check_dist=0.42: TeachPlayer._direction_clear(obj, off, check_dist)
        ok = TeachPlayer._try_avoid_obstacle(obj)
        self.assertTrue(ok)
        self.assertGreater(obj._recovery_yaw, 0.0)
        self.assertEqual(actions, [('turn', 'recover_turn')])

    def test_recorded_speed_profile_playback(self):
        obj = controller([(i * 0.2, 0.) for i in range(8)], False)
        obj._seg_speeds = [0.12, 0.12, 0.12, 0.30, 0.30, 0.30, 0.30, 0.30]
        obj._route = {'use_recorded_speed': True}
        v0, _ = TeachPlayer._pure_pursuit(obj, 0., 0., 0.)
        self.assertAlmostEqual(v0, 0.12, places=3)
        obj._seg_i = 5
        for _ in range(10):
            v1, _ = TeachPlayer._pure_pursuit(obj, 1.0, 0., 0.)
        self.assertAlmostEqual(v1, 0.30, places=3)

    def test_deck_excludes_route_4_until_frontend_command(self):
        r1 = {'name': 'route_1.json', 'deck_exclude': False}
        r4 = {'name': 'route_4.json', 'deck_exclude': True}
        obj = SimpleNamespace(
            deck_routes=[r1], route_map={'route_1.json': r1, 'route_4.json': r4},
            _deck=[], _queued_route=None, _state='cycle_wait', _plan_next=0.0,
            _stop=lambda: None, get_logger=lambda: SimpleNamespace(info=lambda _: None, warning=lambda _: None),
        )
        for _ in range(5):
            self.assertEqual(TeachPlayer._next_route(obj)['name'], 'route_1.json')
        TeachPlayer._on_command(obj, SimpleNamespace(data='run_route:route_4.json'))
        self.assertEqual(obj._state, 'idle')
        self.assertEqual(TeachPlayer._next_route(obj)['name'], 'route_4.json')

    def test_pickup_and_dropoff_trigger_voice_announcements(self):
        spoken = []
        for etype in ('pickup', 'dropoff'):
            obj = SimpleNamespace(
                _event_i=0, _pose=(0., 0., 0.), _route_idx=0, _seg_i=0,
                _route_events=[{'type': etype, 'x': 0., 'y': 0., 'wait_s': 3.0}],
                _speech_clips={'pickup': b'1', 'dropoff': b'2'},
                _stop=lambda: None,
                _announce=lambda k, s: spoken.append((k, s)),
                get_logger=lambda: SimpleNamespace(info=lambda _: None),
            )
            self.assertTrue(TeachPlayer._maybe_trigger_event(obj, 100.0))
        self.assertEqual(spoken, [('pickup', 'wait_event'), ('dropoff', 'wait_event')])

    def test_shuttle_only_stops_when_pedestrian_requested(self):
        spoken = []
        r2 = {'name': 'route_2.json', 'events': [{'type': 'shuttle', 'x': 0., 'y': 0., 'wait_s': 20.0}]}
        obj = SimpleNamespace(
            shuttle_routes=[r2], route_map={'route_2.json': r2},
            _shuttle_idx=0, _shuttle_requested=False, _queued_route=None,
            _state='cycle_wait', _plan_next=0.0,
            _event_i=0, _pose=(0., 0., 0.), _route_idx=0, _seg_i=0,
            _route_events=r2['events'], _speech_clips={'shuttle': b'1'},
            _stop=lambda: None,
            _announce=lambda k, s: spoken.append((k, s)),
            get_logger=lambda: SimpleNamespace(info=lambda _: None, warning=lambda _: None),
        )
        # 未打车时跳过接驳点
        self.assertFalse(TeachPlayer._maybe_trigger_event(obj, 100.0))
        self.assertEqual(spoken, [])
        # 前端触发接驳打车后，立即派发并在接驳点停车播报
        TeachPlayer._on_command(obj, SimpleNamespace(data='run_shuttle'))
        self.assertTrue(obj._shuttle_requested)
        self.assertEqual(obj._queued_route['name'], 'route_2.json')
        obj._event_i = 0
        self.assertTrue(TeachPlayer._maybe_trigger_event(obj, 100.0))
        self.assertEqual(spoken, [('shuttle', 'wait_event')])

    def test_recorded_route_ideal_kinematic_replay(self):
        doc = json.loads((Path(__file__).parent / 'routes/route_1.json').read_text())
        pts = doc['points']
        x, y, yaw = pts[0]['x'], pts[0]['y'], pts[0]['yaw']
        cursor, total_steps, max_error = 0, 0, 0.
        while cursor < len(pts):
            end = cursor + 1
            while end < len(pts) and pts[end]['reverse'] == pts[cursor]['reverse']:
                end += 1
            seg = [(p['x'], p['y']) for p in pts[cursor:end]]
            obj = controller(seg, pts[cursor]['reverse'])
            reached = False
            for step in range(18000):
                if obj._seg_i >= len(seg) - 2 and math.hypot(x-seg[-1][0], y-seg[-1][1]) <= .10:
                    reached = True
                    break
                v, w = TeachPlayer._pure_pursuit(obj, x, y, yaw)
                x += .05 * v * math.cos(yaw)
                y += .05 * v * math.sin(yaw)
                yaw = wrap_angle(yaw + .05 * w)
                nearest = min(math.hypot(x-a, y-b) for a, b in seg)
                max_error = max(max_error, nearest)
                total_steps += 1
            self.assertTrue(reached, f'Segment {cursor}:{end} failed to converge')
            cursor = end
        self.assertLess(max_error, .20)
        print(f'Ideal replay: {total_steps*.05:.1f}s, max distance to sampled points {max_error:.3f}m')

    def test_parallel_start_waits_and_announces_custom_speech(self):
        announced = []
        stopped = []
        obj = SimpleNamespace(
            _pose=(-1.98, -2.95, 2.27),
            _route_events=[{'type': 'parallel_start', 'x': -1.98, 'y': -2.95,
                            'wait_s': 30.0, 'speech': 'parallel_shuttle'}],
            _event_i=0, _route={'use_recorded_speed': True},
            parallel_speed=0.24, max_speed=0.22,
            _speech_clips={'parallel_shuttle': b'\x00\x00'},
            _stop=lambda: stopped.append(True),
            _announce=lambda name, nxt: announced.append((name, nxt)),
            get_logger=lambda: SimpleNamespace(info=lambda m: None),
        )
        paused = TeachPlayer._maybe_trigger_event(obj, 100.0)
        self.assertTrue(paused)
        self.assertEqual(obj._state, 'wait_event')
        self.assertEqual(obj._deadline, 130.0)
        self.assertEqual(announced, [('parallel_shuttle', 'wait_event')])

    def test_event_custom_speech_overrides_default_type(self):
        announced = []
        obj = SimpleNamespace(
            _pose=(-4.50, -0.64, -0.92),
            _route_events=[{'type': 'dropoff', 'x': -4.50, 'y': -0.64,
                            'wait_s': 3.0, 'speech': 'dropoff_shuttle'}],
            _event_i=0, _route={}, max_speed=0.22,
            _speech_clips={'dropoff': b'\x00', 'dropoff_shuttle': b'\x00'},
            _stop=lambda: None,
            _announce=lambda name, nxt: announced.append((name, nxt)),
            get_logger=lambda: SimpleNamespace(info=lambda m: None),
        )
        paused = TeachPlayer._maybe_trigger_event(obj, 10.0)
        self.assertTrue(paused)
        self.assertEqual(announced, [('dropoff_shuttle', 'wait_event')])


if __name__ == '__main__':
    unittest.main()
