"""Audio helpers for the x86 speech adapter."""
from __future__ import annotations

import os
import subprocess
import tempfile
import wave
from typing import Optional, Tuple

import numpy as np

try:
    import sounddevice as sd
except (ImportError, OSError):  # pragma: no cover — missing PortAudio raises OSError
    sd = None

try:
    import webrtcvad
except ImportError:  # pragma: no cover
    webrtcvad = None


def set_volume(percent: int) -> None:
    """Set Master / PCM volume 0-100 via amixer when available."""
    percent = max(0, min(100, int(percent)))
    for control in ("Master", "PCM", "Speaker", "Headphone"):
        try:
            subprocess.run(
                ["amixer", "-q", "sset", control, f"{percent}%"],
                check=False,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
        except FileNotFoundError:
            return


def play_audio(path: str, block: bool = True) -> None:
    """Play a wav/audio file. Prefers sounddevice, falls back to paplay/aplay."""
    if not path or not os.path.isfile(path):
        # No-mic / missing prompt wav: do not crash chat nodes
        return

    if sd is not None:
        try:
            import soundfile as sf

            data, rate = sf.read(path, dtype="float32")
            sd.play(data, rate)
            if block:
                sd.wait()
            return
        except Exception:
            pass

    players = [
        ["paplay", path],
        ["aplay", "-q", path],
        ["ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", path],
    ]
    for cmd in players:
        try:
            if block:
                subprocess.run(cmd, check=False)
            else:
                subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return
        except FileNotFoundError:
            continue
    raise RuntimeError(f"no audio player available for {path}")


def _write_wav(path: str, pcm: np.ndarray, rate: int, channels: int = 1) -> None:
    pcm16 = np.clip(pcm, -1.0, 1.0)
    pcm16 = (pcm16 * 32767.0).astype(np.int16)
    with wave.open(path, "wb") as wf:
        wf.setnchannels(channels)
        wf.setsampwidth(2)
        wf.setframerate(rate)
        wf.writeframes(pcm16.tobytes())


def record_until_silence(
    rate: int = 16000,
    channels: int = 1,
    device: Optional[int] = None,
    max_seconds: float = 12.0,
    silence_seconds: float = 1.0,
    start_timeout: float = 6.0,
    aggressiveness: int = 2,
) -> Tuple[np.ndarray, int]:
    """
    Record from mic until trailing silence (WebRTC VAD) or max duration.
    Returns float32 mono PCM in [-1, 1] and sample rate.
    """
    if sd is None:
        raise RuntimeError(
            "no microphone backend (sounddevice/PortAudio). "
            "This PC uses text input via llm_chat_gui — mic ASR is disabled."
        )

    frame_ms = 30
    frame_len = int(rate * frame_ms / 1000)
    if rate not in (8000, 16000, 32000, 48000):
        raise ValueError("VAD requires rate in {8000,16000,32000,48000}")

    vad = webrtcvad.Vad(aggressiveness) if webrtcvad is not None else None
    frames = []
    voiced_seen = False
    silent_run = 0
    total = 0
    max_frames = int(max_seconds * 1000 / frame_ms)
    start_frames = int(start_timeout * 1000 / frame_ms)
    silence_need = int(silence_seconds * 1000 / frame_ms)

    with sd.RawInputStream(
        samplerate=rate,
        blocksize=frame_len,
        device=device,
        dtype="int16",
        channels=channels,
    ) as stream:
        while total < max_frames:
            data, _ = stream.read(frame_len)
            raw = bytes(data)
            total += 1

            if channels > 1:
                arr = np.frombuffer(raw, dtype=np.int16).reshape(-1, channels)
                mono = arr.mean(axis=1).astype(np.int16)
                raw = mono.tobytes()
            else:
                mono = np.frombuffer(raw, dtype=np.int16)

            if vad is not None:
                is_speech = vad.is_speech(raw, rate)
            else:
                # energy fallback
                is_speech = float(np.mean(np.abs(mono.astype(np.float32)))) > 350.0

            if is_speech:
                voiced_seen = True
                silent_run = 0
                frames.append(mono.copy())
            else:
                if voiced_seen:
                    frames.append(mono.copy())
                    silent_run += 1
                    if silent_run >= silence_need:
                        break
                elif total >= start_frames:
                    # no voice after start_timeout
                    break

    if not frames:
        return np.zeros(0, dtype=np.float32), rate

    pcm = np.concatenate(frames).astype(np.float32) / 32768.0
    return pcm, rate


def record_to_wav(
    path: Optional[str] = None,
    rate: int = 16000,
    channels: int = 1,
    device: Optional[int] = None,
    **kwargs,
) -> str:
    pcm, rate = record_until_silence(rate=rate, channels=1, device=device, **kwargs)
    if path is None:
        fd, path = tempfile.mkstemp(suffix=".wav")
        os.close(fd)
    _write_wav(path, pcm, rate, channels=1)
    return path


def get_device(kind: str = "input"):
    if sd is None:
        return None
    return sd.default.device[0 if kind == "input" else 1]
