"""Action panel transport: validated one-shot intents, no ownership changes."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from remote_input import Input, ActionRefused, action_intent, AXES
from controls import Controller, ControlError


class Native:
    def __init__(self):
        self.calls = []
        self.skills = {'accepted': True, 'skills': [{'name': 'roulade', 'duration': 3.0}],
                       'built_in': ['ground_pick', 'sit_toggle'],
                       'expressions': [{'name': 'yes', 'label': '点头', 'meaning': '同意',
                                        'skill': 'emotion_yes', 'silent': False, 'seconds': 2}]}
        self.refuse = None

    def request(self, method, params=None):
        self.calls.append((method, params))
        if method == 'robot.skills':
            return self.skills
        if self.refuse and method == 'robot.do' and params.get('skill') == self.refuse:
            raise ActionRefused('the policy is not driving — press Start on the pad')
        return {'accepted': True, 'status': 'accepted'}

    def notify(self, calls):
        self.calls.extend(calls)

    def close(self):
        pass


class ActionIntentTests(unittest.TestCase):
    def setUp(self):
        self.robot = Native()
        self.now = 0
        self.input = Input(self.robot, lambda: self.now)

    def act(self, intent, owner='webpage-261'):
        return self.input.command({'action': 'action', 'owner': owner, 'intent': intent})

    def test_installed_skill_is_forwarded_once(self):
        result = self.act({'method': 'robot.do', 'params': {'skill': 'ground_pick'}})
        self.assertTrue(result['accepted'])
        self.assertEqual(result['intent'], 'robot.do')
        self.assertEqual(self.robot.calls, [('robot.do', {'skill': 'ground_pick'})])

    def test_refusal_keeps_reason_and_does_not_release_held_intents(self):
        frame = {'buttons': ['start'], 'axes': dict.fromkeys(AXES, 0)}
        self.input.command({'action': 'state', 'owner': 'webpage-261', 'frame': frame})
        self.assertEqual(self.input.owner, 'webpage-261')
        self.robot.refuse = 'roulade'
        before = len(self.robot.calls)
        result = self.act({'method': 'robot.do', 'params': {'skill': 'roulade'}})
        self.assertFalse(result['accepted'])
        self.assertIn('press Start', result['reason'])
        # A refused button press must not cost the page its pad ownership.
        self.assertEqual(self.input.owner, 'webpage-261')
        self.assertIsNotNone(self.input.deadline)
        # Nor may it emit the zero-velocity intent a release would.
        self.assertEqual([call for call in self.robot.calls[before:] if call[0] == 'robot.move'], [])

    def test_physical_pad_takeover_refuses_the_press(self):
        self.input.hotplug([{'name': 'Xbox'}])
        result = self.act({'method': 'robot.do', 'params': {'skill': 'ground_pick'}})
        self.assertFalse(result['accepted'])
        self.assertIn('实体手柄已接管', result['reason'])
        self.assertFalse(any(m == 'robot.do' for m, _ in self.robot.calls))

    def test_another_page_holding_the_pad_is_respected(self):
        self.input.command({'action': 'state', 'owner': 'other-page-261',
                            'frame': {'buttons': [], 'axes': dict.fromkeys(AXES, 0)}})
        self.input.owner = 'other-page-261'
        result = self.act({'method': 'robot.do', 'params': {'skill': 'ground_pick'}})
        self.assertFalse(result['accepted'])
        self.assertIn('另一网页正在控制', result['reason'])

    def test_catalog_is_read_only_and_passes_the_report_through(self):
        result = self.input.command({'action': 'catalog', 'owner': 'webpage-261'})
        self.assertTrue(result['accepted'])
        self.assertEqual(result['catalog']['built_in'], ['ground_pick', 'sit_toggle'])
        self.assertEqual(self.robot.calls, [('robot.skills', {})])

    def test_malformed_intents_never_reach_the_robot(self):
        bad = [
            {'method': 'robot.relax', 'params': {}},
            {'method': 'robot.do', 'params': {}},
            {'method': 'robot.do', 'params': {'skill': 'Ground Pick'}},
            {'method': 'robot.do', 'params': {'skill': 'ground_pick', 'x': 1}},
            {'method': 'robot.mouth', 'params': {'open': float('nan')}},
            {'method': 'robot.head', 'params': {'head_yaw': 4.0}},
            {'method': 'robot.head', 'params': {'unknown_axis': 0.0}},
            {'method': 'robot.do'},
            {'method': 'robot.init', 'params': {'speed': 1}},
            {'method': 'robot.enable', 'params': {'on': True}},
            {'method': 'robot.enable', 'params': {'on': 'yes', 'toggle': True}},
            {'method': 'robot.move', 'params': {'vx': .31, 'vy': 0, 'vyaw': 0}},
            {'method': 'robot.move', 'params': {'vx': 0, 'vy': 0, 'vyaw': float('inf')}},
            {'method': 'robot.move', 'params': {'vx': 0, 'vy': 0}},
        ]
        for intent in bad:
            with self.assertRaises(ValueError):
                self.act(intent)
        self.assertEqual(self.robot.calls, [])

    def test_walk_and_start_are_the_pads_own_intents(self):
        self.act({'method': 'robot.move', 'params': {'vx': 0.2, 'vy': 0, 'vyaw': -0.7}})
        self.act({'method': 'robot.init', 'params': {}})
        self.act({'method': 'robot.enable', 'params': {'on': False, 'toggle': True}})
        self.assertEqual(self.robot.calls, [
            ('robot.move', {'vx': 0.2, 'vy': 0.0, 'vyaw': -0.7}),
            ('robot.init', {}),
            ('robot.enable', {'on': False, 'toggle': True}),
        ])

    def test_head_and_mouth_are_normalised(self):
        self.act({'method': 'robot.head', 'params': {'head_yaw': 0.5, 'neck_pitch': -0.25}})
        self.act({'method': 'robot.mouth', 'params': {'open': 1}})
        self.assertEqual(self.robot.calls[0], ('robot.head', {
            'neck_pitch': -0.25, 'head_pitch': 0.0, 'head_yaw': 0.5, 'head_roll': 0.0}))
        self.assertEqual(self.robot.calls[1], ('robot.mouth', {'open': 1.0}))


class ControllerActionTests(unittest.TestCase):
    class Store:
        connection_paused = None

        def __init__(self):
            self.snapshot_data = {'service_compatible': True,
                                  'bus': {'mode': 'motion', 'phase': 'control'}, 'channels': {}, 'system': {}}

        def snapshot(self):
            return self.snapshot_data

        def peek(self):
            return self.snapshot_data

    class Transport:
        connected = True
        pad_status = {}
        audio_status = {'status': 'idle'}
        log = None

        def __init__(self):
            self.calls = []
            self.result = {'accepted': True, 'intent': 'robot.do', 'result': {'accepted': True}}

        def call(self, command):
            self.calls.append(command)
            return self.result

    def setUp(self):
        self.store = self.Store()
        self.transport = self.Transport()
        self.controller = Controller(self.store, transport=self.transport)

    def request(self, seq=1, **extra):
        return {'action': 'action', 'client': 'actions-261', 'seq': seq,
                'intent': {'method': 'robot.do', 'params': {'skill': 'kick_right'}}, **extra}

    def test_press_is_forwarded_without_touching_pad_bookkeeping(self):
        result = self.controller.handle(self.request())
        self.assertTrue(result['accepted'])
        self.assertEqual(self.transport.calls, [{'action': 'action', 'owner': 'actions-261',
                                                  'intent': {'method': 'robot.do', 'params': {'skill': 'kick_right'}}}])
        self.assertEqual(self.controller.pad, {})

    def test_unknown_extra_field_is_refused(self):
        with self.assertRaises(ControlError):
            self.controller.handle(self.request(skill='x'))

    def test_replayed_sequence_is_refused(self):
        self.controller.handle(self.request(seq=5))
        with self.assertRaises(ControlError):
            self.controller.handle(self.request(seq=5))

    def test_ai_action_in_progress_is_not_queued(self):
        self.controller.ai_input_owner = 'a' * 32
        with self.assertRaises(ControlError) as caught:
            self.controller.handle(self.request())
        self.assertIn('AI 动作执行中', str(caught.exception))
        self.assertEqual(self.transport.calls, [])

    def test_service_mode_is_refused_before_any_action(self):
        self.store.snapshot_data = dict(self.store.snapshot_data, service_compatible=False)
        with self.assertRaises(ControlError):
            self.controller.handle(self.request())
        self.assertEqual(self.transport.calls, [])


if __name__ == '__main__':
    unittest.main()