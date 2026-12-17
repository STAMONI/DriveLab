"""离线 mock 模型与 RAG 的测试。"""

import pytest

from fishbot_multi.voice.providers import MockLLM, ProviderError, build_llm
from fishbot_multi.voice.rag import KnowledgeBase
from fishbot_multi.voice.schema import parse_intent


def _ask(text):
    raw = MockLLM().chat([{'role': 'user', 'content': text}])
    import json
    return parse_intent(json.loads(raw))


def test_mock_maps_stop_and_forward():
    assert _ask('停车').action == 'stop'
    intent = _ask('往前走半米')
    assert intent.action == 'forward'
    assert intent.args['distance_m'] == pytest.approx(0.5)


def test_mock_maps_lane_and_u_turn():
    intent = _ask('用外道逆时针跑两圈')
    assert intent.action == 'drive_lane'
    assert intent.args['lane'] == 'outer'
    assert intent.args['direction'] == 'ccw'
    assert intent.args['laps'] == 2

    assert _ask('原地掉头').args['mode'] == 'differential'
    assert _ask('掉头').args['mode'] == 'arc'


def test_mock_falls_back_to_chat():
    assert _ask('今天天气怎么样').action == 'chat'


def test_build_llm_validation():
    assert isinstance(build_llm('mock'), MockLLM)
    with pytest.raises(ProviderError):
        build_llm('openai', base_url='', model='')
    with pytest.raises(ProviderError):
        build_llm('nonsense')


def test_knowledge_search(tmp_path):
    (tmp_path / 'rules.md').write_text(
        '## 车道\n靠右行驶，外道逆时针。\n\n## 红绿灯\n红灯停，绿灯行。\n',
        encoding='utf-8')
    kb = KnowledgeBase(str(tmp_path))
    assert kb.chunks
    hit = kb.search('红灯怎么办')
    assert '红灯停' in hit
    assert kb.search('') == ''
