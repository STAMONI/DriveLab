"""任务 YAML 校验单测。"""

import os

import pytest
import yaml

from fishbot_tasks.mission_spec import SpecError, load_spec

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MISSIONS = os.path.join(PKG, 'config', 'missions.yaml')


@pytest.fixture()
def raw():
    with open(MISSIONS, encoding='utf-8') as fh:
        return yaml.safe_load(fh)


def _load(tmp_path, data):
    path = tmp_path / 'missions.yaml'
    path.write_text(yaml.safe_dump(data, allow_unicode=True), encoding='utf-8')
    return load_spec(str(path))


def test_shipped_missions_are_valid():
    spec = load_spec(MISSIONS)
    assert {'shuttle', 'delivery', 'construction', 'slope'} <= set(spec['missions'])
    assert 'slot_2' in spec['landmarks'] and 'cuboid' in spec['landmarks']
    assert 'construction' in spec['zones']


def test_unknown_step_kind(tmp_path, raw):
    raw['missions']['delivery']['steps'][0]['kind'] = 'fly'
    with pytest.raises(SpecError, match='kind'):
        _load(tmp_path, raw)


def test_unknown_landmark_in_stop_at(tmp_path, raw):
    raw['missions']['delivery']['steps'][0]['stop_at'][0]['landmark'] = 'nowhere'
    with pytest.raises(SpecError, match='nowhere'):
        _load(tmp_path, raw)


def test_zone_polygon_too_short(tmp_path, raw):
    raw['zones']['construction']['polygon'] = [[0.0, 0.0], [1.0, 0.0]]
    with pytest.raises(SpecError, match='polygon'):
        _load(tmp_path, raw)


def test_park_in_slot_needs_lane_landmark(tmp_path, raw):
    del raw['landmarks']['slot_1_lane']
    with pytest.raises(SpecError, match='slot_1_lane'):
        _load(tmp_path, raw)


def test_drive_distance_zero(tmp_path, raw):
    raw['missions']['delivery']['steps'] = [{'kind': 'drive', 'distance': 0.0}]
    with pytest.raises(SpecError, match='distance'):
        _load(tmp_path, raw)


def test_park_side_needs_front_landmark(tmp_path, raw):
    del raw['landmarks']['slot_side_front']
    with pytest.raises(SpecError, match='slot_side_front'):
        _load(tmp_path, raw)


def test_park_side_defaults(tmp_path, raw):
    raw['missions']['shuttle']['steps'] = [{'kind': 'park_side'}]
    spec = _load(tmp_path, raw)
    step = spec['missions']['shuttle']['steps'][0]
    assert step['slot'] == 'slot_side'
    assert step['front'] == 'slot_side_front'
    assert step['dwell'] == pytest.approx(10.0)
    assert step['speed'] == pytest.approx(0.05)


def test_unknown_zone_reference(tmp_path, raw):
    raw['missions']['construction']['steps'][0]['avoid_zones'] = ['no_such_zone']
    with pytest.raises(SpecError, match='no_such_zone'):
        _load(tmp_path, raw)