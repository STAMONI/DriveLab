#!/usr/bin/env python3
"""Generate demo announcement WAVs (16 kHz mono PCM16) using Doubao voice.

Defaults to Seeduplex 3.0 (`zh_female_vv_jupiter_bigtts`, reading
DOUBAO_VOICE_API_KEY / DOUBAO_VOICE_URL / DOUBAO_VOICE_SPEAKER /
DOUBAO_VOICE_PROTO_VER), with `--engine espeak` offline fallback.
"""
import argparse
import asyncio
import audioop
import base64
import ctypes
import ctypes.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import wave

PHRASES = {
    'start': '准备就绪，即将开始巡航。',
    'light_wait': '正在等待红绿灯，识别到绿灯后继续行驶。',
    'green': '识别到绿灯，即将继续巡航。',
    'reverse': '即将倒车入位，请注意车后方。',
    'complete': '已到达终点，本次演示结束。',
    'obstacle': '检测到障碍，停车等待。',
    'resume': '即将继续行驶。',
    'turn': '正在原地调整方向，确认通道后继续行驶。',
    'light_error': '暂时无法确认绿灯，保持停车，本次演示暂停。',
    'pickup': '正在环岛取货，请稍候。',
    'dropoff': '正在送货卸货，请稍候。',
    'shuttle': '正在接驳站点停靠，请上下车。',
    'charging': '正在无线充电，请稍候。',
    'parallel_shuttle': '收到接驳请求，正在等待行人。',
    'dropoff_shuttle': '送达行人和货物。',
}

DEFAULT_VOICE_URL = 'wss://openspeech.bytedance.com/api/v3/duplex/realtime/dialogue'
DEFAULT_VOICE_API_KEY = ''
DEFAULT_VOICE_SPEAKER = 'zh_female_vv_jupiter_bigtts'
DEFAULT_VOICE_PROTO_VER = '1.2.6.1'


def _espeak_pcm16_16k_batch(phrases):
    """Initialize espeak-ng once for all phrases (re-init after Terminate can hang)."""
    library = ctypes.util.find_library('espeak-ng')
    if not library:
        raise RuntimeError('需要安装 libespeak-ng1 和 espeak-ng-data')
    lib = ctypes.CDLL(library)
    lib.espeak_Initialize.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_char_p, ctypes.c_int]
    lib.espeak_Initialize.restype = ctypes.c_int
    rate = lib.espeak_Initialize(2, 0, None, 0)
    if rate <= 0:
        raise RuntimeError('无法初始化本机语音合成')
    callback_type = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.POINTER(ctypes.c_short), ctypes.c_int, ctypes.c_void_p)
    chunks = []

    @callback_type
    def callback(samples, count, events):
        if samples and count > 0:
            chunks.append(ctypes.string_at(samples, count * 2))
        return 0

    lib.espeak_SetSynthCallback.argtypes = [callback_type]
    lib.espeak_SetSynthCallback(callback)
    lib.espeak_SetVoiceByName.argtypes = [ctypes.c_char_p]
    if lib.espeak_SetVoiceByName(b'cmn') != 0:
        raise RuntimeError('本机未安装普通话音色')
    lib.espeak_SetParameter(1, 155, 0)
    lib.espeak_SetParameter(2, 100, 0)
    lib.espeak_Synth.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_uint,
                               ctypes.c_int, ctypes.c_uint, ctypes.c_uint,
                               ctypes.c_void_p, ctypes.c_void_p]
    out_pcms = {}
    try:
        for name, text in phrases.items():
            chunks.clear()
            payload = text.encode('utf-8') + b'\x00'
            buf = ctypes.create_string_buffer(payload)
            result = lib.espeak_Synth(buf, len(payload), 0, 1, 0, 1 | 0x1000, None, None)
            if result:
                raise RuntimeError(f'语音合成失败: {result}')
            lib.espeak_Synchronize()
            pcm = b''.join(chunks)
            if not pcm:
                raise RuntimeError('语音合成返回空数据')
            pcm, _ = audioop.ratecv(pcm, 2, 1, rate, 16000, None)
            out_pcms[name] = pcm
        return out_pcms
    finally:
        lib.espeak_Terminate()


async def _doubao_synthesize_one(text, prompt_pcm, url, api_key, speaker, proto_ver):
    from websockets.asyncio.client import connect

    async with connect(url, additional_headers={'X-Api-Key': api_key},
                       open_timeout=10, close_timeout=2) as ws:
        await ws.send(json.dumps({
            'type': 'session.create',
            'event_id': 'e0',
            'session': {
                'model': proto_ver,
                'voice': speaker,
                'input_audio_format': 'pcm16',
                'output_audio_format': 'pcm16',
                'input_audio_sample_rate': 16000,
                'output_audio_sample_rate': 24000,
                'instructions': (
                    '你是车载语音播报员。请只原封不动地朗读下面这句话，'
                    f'不要加任何前缀、后缀或多余的字：{text}'
                ),
            },
        }, ensure_ascii=False))
        await ws.recv()

        for idx, off in enumerate(range(0, len(prompt_pcm), 640)):
            await ws.send(json.dumps({
                'type': 'input_audio_buffer.append',
                'event_id': f'a{off}',
                'audio': base64.b64encode(prompt_pcm[off:off + 640]).decode('ascii'),
            }))
            if idx % 5 == 0:
                await asyncio.sleep(0.02)
        sil = base64.b64encode(b'\x00' * 640).decode('ascii')
        for i in range(50):
            await ws.send(json.dumps({
                'type': 'input_audio_buffer.append',
                'event_id': f's{i}',
                'audio': sil,
            }))
            if i % 5 == 0:
                await asyncio.sleep(0.02)
        await ws.send(json.dumps({'type': 'input_audio_buffer.commit', 'event_id': 'c1'}))

        out_24k = bytearray()
        said = ''
        audio_done = False
        text_done = False
        deadline = asyncio.get_running_loop().time() + 12.0
        while not (audio_done and text_done):
            rem = deadline - asyncio.get_running_loop().time()
            if rem <= 0:
                break
            try:
                raw = await asyncio.wait_for(ws.recv(), timeout=min(3.0, rem))
            except asyncio.TimeoutError:
                break
            if isinstance(raw, (bytes, bytearray)):
                out_24k.extend(raw)
                continue
            ev = json.loads(raw)
            etype = ev.get('type', '')
            if etype in ('response.audio.delta', 'response.output_audio.delta'):
                b64 = ev.get('delta') or ev.get('audio') or ''
                if b64:
                    out_24k.extend(base64.b64decode(b64))
            elif etype in ('response.audio.done', 'response.output_audio.done'):
                audio_done = True
            elif etype in ('response.output_text.done', 'response.text.done'):
                said = ev.get('text') or ev.get('transcript') or ''
                text_done = True
            elif etype in ('response.done', 'response.completed'):
                if out_24k:
                    break
            elif etype == 'error':
                raise RuntimeError(f'豆包合成报错: {ev}')

        if not out_24k:
            raise RuntimeError(f'豆包返回空音频: {text}')
        raw = bytes(out_24k)
        if raw.startswith(b'OggS'):
            ffmpeg = shutil.which('ffmpeg') or '/home/lzt/miniconda3/envs/paraview/bin/ffmpeg'
            if not os.path.exists(ffmpeg):
                raise RuntimeError('豆包返回 Ogg/Opus 音频，需要 ffmpeg 解码')
            proc = subprocess.run(
                [ffmpeg, '-hide_banner', '-loglevel', 'error',
                 '-f', 'ogg', '-i', 'pipe:0',
                 '-f', 's16le', '-ac', '1', '-ar', '16000', 'pipe:1'],
                input=raw, stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=False,
            )
            if proc.returncode != 0 or not proc.stdout:
                raise RuntimeError(f'ffmpeg 解码失败: {proc.stderr.decode(errors="replace")}')
            return proc.stdout, said
        if len(raw) % 2:
            raw = raw[:-1]
        pcm_16k, _ = audioop.ratecv(raw, 2, 1, 24000, 16000, None)
        return pcm_16k, said


def _write_wav(path, pcm_16k):
    pcm = pcm_16k + (b'\x00' * 8000)  # 末尾 0.25s 静音
    with wave.open(str(path), 'wb') as wav:
        wav.setnchannels(1)
        wav.setsampwidth(2)
        wav.setframerate(16000)
        wav.writeframes(pcm)
    return len(pcm) / 32000.0


def main():
    ap = argparse.ArgumentParser(description='生成示教播报 WAV（默认豆包音色）')
    ap.add_argument('--engine', choices=('doubao', 'espeak'), default='doubao')
    ap.add_argument('--speaker', default=os.environ.get('DOUBAO_VOICE_SPEAKER', DEFAULT_VOICE_SPEAKER))
    ap.add_argument('--only', nargs='*', default=None, help='仅生成指定名称的语音（默认全量）')
    args = ap.parse_args()

    phrases = ({k: PHRASES[k] for k in args.only if k in PHRASES}
               if args.only else PHRASES)
    out = Path(__file__).resolve().parent / 'audio'
    out.mkdir(exist_ok=True)

    trigger_pcm = _espeak_pcm16_16k_batch({'trigger': '请播报'})['trigger']

    if args.engine == 'espeak':
        prompts = _espeak_pcm16_16k_batch(phrases)
        for name, text in phrases.items():
            dur = _write_wav(out / f'{name}.wav', prompts[name])
            print(f'[espeak] {name}: {dur:.2f}s {text}')
        return

    url = os.environ.get('DOUBAO_VOICE_URL', DEFAULT_VOICE_URL).strip()
    api_key = os.environ.get('DOUBAO_VOICE_API_KEY', DEFAULT_VOICE_API_KEY).strip()
    proto_ver = os.environ.get('DOUBAO_VOICE_PROTO_VER', DEFAULT_VOICE_PROTO_VER).strip()

    async def _run():
        for name, text in phrases.items():
            pcm_16k, said = await _doubao_synthesize_one(
                text, trigger_pcm, url, api_key, args.speaker, proto_ver)
            dur = _write_wav(out / f'{name}.wav', pcm_16k)
            print(f'[doubao:{args.speaker}] {name}: {dur:.2f}s -> {said or text}')

    asyncio.run(_run())


if __name__ == '__main__':
    main()
