"""Voice commands from the computer: record a sentence with the PC microphone and let the board's WeNet model
transcribe it (docs/current/54 §3.5: the board's microphone captures no sound, the PC records and the board
recognises).

    python dev/tools/voice_pc.py --gateway http://192.168.137.100:8090 --arm        # loop until Ctrl-C
    python dev/tools/voice_pc.py --gateway ... --once --seconds 3
    python dev/tools/voice_pc.py --gateway ... --wav say.wav                       # send an existing WAV instead

The recording goes to the gateway's `POST /api/interact/wav` (WAV body, X-Token); the gateway transcribes with
the board's WeNet (.om), then runs the same keyword rules as a debug sentence: 开始 / 停止 / 回位 / 扫描 / 叠罗汉 /
搬运 / 跳舞 / 抓取 / 松爪. The gateway must be armed (`--arm` or the page's 武装 checkbox). Windows only for the
MCI recorder; --wav works on any OS. numpy is used to resample 22.05 kHz -> 16 kHz (the model's input).
"""
from __future__ import annotations

import argparse
import ctypes
import json
import math
import os
import struct
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
import wave
from pathlib import Path

RATE_OUT = 16000


def post_json(url, payload, token, timeout=20):
    req = urllib.request.Request(url, data=json.dumps(payload).encode("utf-8"), method="POST",
                                 headers={"Content-Type": "application/json", "X-Token": token})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        body = exc.read().decode("utf-8", "replace")
        try:
            return json.loads(body)
        except ValueError:
            return {"ok": False, "error": f"HTTP {exc.code}: {body[:200]}"}


def post_wav(url, wav_bytes, token, timeout=60):
    req = urllib.request.Request(url, data=wav_bytes, method="POST",
                                 headers={"Content-Type": "audio/wav", "X-Token": token})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        body = exc.read().decode("utf-8", "replace")
        try:
            return json.loads(body)
        except ValueError:
            return {"ok": False, "error": f"HTTP {exc.code}: {body[:200]}"}


def _mci(cmd):
    winmm = ctypes.windll.winmm
    buf = ctypes.create_unicode_buffer(512)
    code = winmm.mciSendStringW(cmd, buf, 511, None)
    if code:
        err = ctypes.create_unicode_buffer(512)
        winmm.mciGetErrorStringW(code, err, 511)
        raise RuntimeError(f"{cmd!r}: {err.value}")
    return buf.value


def record_windows(seconds: float, gain_db: float = 0.0) -> bytes:
    """Record `seconds` from the Windows default microphone via MCI (22.05 kHz mono 16-bit), return a 16 kHz
    16-bit mono WAV. 16 kHz/44.1 kHz recording is refused by the waveaudio device on this PC (2026-12-18),
    22.05 kHz works; numpy resamples."""
    import numpy as np

    path = tempfile.mktemp(suffix=".wav")
    try:
        try:
            _mci("close cap")
        except RuntimeError:
            pass
        _mci("open new type waveaudio alias cap")
        _mci("set cap time format milliseconds")
        _mci("set cap channels 1")
        _mci("set cap samplespersec 22050")
        _mci("set cap bitspersample 16")
        _mci("record cap")
        time.sleep(seconds)
        _mci("stop cap")
        _mci("save cap " + path)
        _mci("close cap")
        with wave.open(path, "rb") as w:
            rate, ch, width, frames = w.getframerate(), w.getnchannels(), w.getsampwidth(), w.getnframes()
            raw = w.readframes(frames)
    finally:
        Path(path).unlink(missing_ok=True)
    x = np.frombuffer(raw, dtype="<i2").astype(np.float32) if width == 2 else np.zeros(0, np.float32)
    if ch == 2:
        x = x.reshape(-1, 2).mean(axis=1)
    if len(x) == 0:
        raise RuntimeError("microphone captured no samples")
    n = max(1, int(round(len(x) * RATE_OUT / rate)))
    y = np.interp(np.linspace(0, len(x) - 1, n), np.arange(len(x)), x)
    if gain_db:
        y = y * (10 ** (gain_db / 20.0))
    y = np.clip(np.round(y), -32768, 32767).astype("<i2")
    import io
    out = io.BytesIO()
    with wave.open(out, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(RATE_OUT)
        w.writeframes(y.tobytes())
    return out.getvalue()


def read_wav_file(path: Path) -> bytes:
    with wave.open(str(path), "rb") as w:
        if (w.getnchannels(), w.getsampwidth(), w.getframerate()) == (1, 2, RATE_OUT):
            return path.read_bytes()
        raw = w.readframes(w.getnframes())
        rate, ch, width = w.getframerate(), w.getnchannels(), w.getsampwidth()
    import numpy as np
    x = np.frombuffer(raw, dtype="<i2").astype(np.float32)
    if ch == 2:
        x = x.reshape(-1, 2).mean(axis=1)
    n = max(1, int(round(len(x) * RATE_OUT / rate)))
    y = np.clip(np.round(np.interp(np.linspace(0, len(x) - 1, n), np.arange(len(x)), x)), -32768, 32767).astype("<i2")
    import io
    out = io.BytesIO()
    with wave.open(out, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(RATE_OUT)
        w.writeframes(y.tobytes())
    return out.getvalue()


def gateway_token(gateway: str) -> str:
    tok = os.environ.get("ARM_GATEWAY_TOKEN")
    if tok:
        return tok
    host = gateway.split("//", 1)[-1].split("/", 1)[0].split(":")[0]
    try:
        r = subprocess.run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", f"root@{host}",
                            "cat /root/arm-app/data/gateway_token"], capture_output=True, timeout=20, check=False)
        if r.returncode == 0 and r.stdout.strip():
            return r.stdout.decode().strip()
    except (OSError, subprocess.SubprocessError):
        pass
    return ""


def show(result: dict) -> None:
    t = result.get("text")
    status = result.get("status") or ("error" if result.get("error") else "?")
    cmd = result.get("command")
    print(f"[{time.strftime('%H:%M:%S')}] 听到「{t}」→ {status}"
          f"{(' / ' + str(cmd)) if cmd else ''}"
          f"{('（' + str(result.get('reason') or result.get('error')) + '）') if (result.get('reason') or result.get('error')) else ''}",
          flush=True)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gateway", default="http://192.168.137.100:8090", help="网关地址（板上 :8090）")
    ap.add_argument("--token", default=None, help="网关 token（默认 env ARM_GATEWAY_TOKEN 或 ssh 读板上文件）")
    ap.add_argument("--seconds", type=float, default=3.0, help="每段录音秒数（≤14）")
    ap.add_argument("--once", action="store_true", help="只录一次就退出")
    ap.add_argument("--wav", help="不发麦克风：发送一个已有 WAV 文件")
    ap.add_argument("--arm", action="store_true", help="先 POST /api/interact/arm 武装（除停止外都要武装）")
    ap.add_argument("--gain-db", type=float, default=0.0, help="录音增益（dB）")
    a = ap.parse_args(argv)
    tok = a.token if a.token is not None else gateway_token(a.gateway)
    base = a.gateway.rstrip("/")
    if a.arm:
        out = post_json(base + "/api/interact/arm", {"armed": True}, tok)
        print("arm:", out.get("status") or out.get("error"), flush=True)
    if a.wav:
        show(post_wav(base + "/api/interact/wav", read_wav_file(Path(a.wav)), tok))
        return 0
    if sys.platform != "win32":
        print("MCI 录音只在 Windows 上；请用 --wav 发送文件", file=sys.stderr)
        return 2
    print(f"录音 {a.seconds:.1f} s → {base}/api/interact/wav（Ctrl-C 退出）", flush=True)
    try:
        while True:
            wav = record_windows(a.seconds, a.gain_db)
            show(post_wav(base + "/api/interact/wav", wav, tok))
            if a.once:
                return 0
            time.sleep(0.2)
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
