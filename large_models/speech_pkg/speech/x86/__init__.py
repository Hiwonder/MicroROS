"""
x86_64 / generic-PC adapter for the speech library.

Mirrors the board-side speech.so surface used by large_models demos:
  OpenAIAPI, OllamaAPI, RealTimeASR/TTS, RealTimeOpenAIASR/TTS,
  play_audio, set_volume, Offline* helpers.
"""

from .audio import get_device, play_audio, set_volume
from .asr import OfflineRealTimeASR, RealTimeASR, RealTimeOpenAIASR
from .llm import OllamaAPI, OpenAIAPI
from .tts import OfflineRealTimeTTS, RealTimeOpenAITTS, RealTimeTTS

__all__ = [
    "OpenAIAPI",
    "OllamaAPI",
    "RealTimeASR",
    "RealTimeOpenAIASR",
    "OfflineRealTimeASR",
    "RealTimeTTS",
    "RealTimeOpenAITTS",
    "OfflineRealTimeTTS",
    "play_audio",
    "set_volume",
    "get_device",
]
