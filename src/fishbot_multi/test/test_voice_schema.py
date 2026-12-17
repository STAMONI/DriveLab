"""意图协议校验测试。"""

import pytest

from fishbot_multi.voice.schema import (
    IntentError, allowed_actions, describe_actions, parse_intent)


def test_forward_defaults():
    intent = parse_intent({'action': 'forward', 'args': {'distance_m': 1.2}})
    assert intent.action == 'forward'
    assert intent.args['distance_m'] == pytest.approx(1.2)
    assert intent.args['speed'] == pytest.approx(0.15)


def test_drive_lane_requires_lane_and_direction():
    with pytest.raises(IntentError):
        parse_intent({'action': 'drive_lane', 'args': {'lane': 'outer'}})
    intent = parse_intent({'action': 'drive_lane', 'args': {
        'lane': 'inner', 'direction': 'cw', 'laps': 2}})
    assert intent.args['laps'] == 2


def test_rejects_unknown_action_and_args():
    with pytest.raises(IntentError):
        parse_intent({'action': 'fly'})
    with pytest.raises(IntentError):
        parse_intent({'action': 'stop', 'args': {'speed': 1.0}})


def test_rejects_out_of_range_speed():
    with pytest.raises(IntentError):
        parse_intent({'action': 'forward',
                      'args': {'distance_m': 1.0, 'speed': 2.0}})


def test_plan_steps_are_validated():
    payload = {'action': 'plan', 'args': {'steps': [
        {'action': 'u_turn', 'args': {'mode': 'arc'}},
        {'action': 'wait_green', 'args': {'timeout_s': 30}},
    ]}}
    intent = parse_intent(payload)
    assert [s['action'] for s in intent.args['steps']] == ['u_turn', 'wait_green']
    with pytest.raises(IntentError):
        parse_intent({'action': 'plan', 'args': {'steps': [{'action': 'plan'}]}})
    with pytest.raises(IntentError):
        parse_intent({'action': 'plan', 'args': {'steps': []}})


def test_chat_needs_text_and_say_is_kept():
    intent = parse_intent({'action': 'chat', 'args': {'text': '你好'},
                           'say': '你好呀'})
    assert intent.say == '你好呀'
    with pytest.raises(IntentError):
        parse_intent({'action': 'chat'})


def test_describe_actions_lists_every_action():
    text = describe_actions()
    for action in allowed_actions():
        assert f'`{action}`' in text
