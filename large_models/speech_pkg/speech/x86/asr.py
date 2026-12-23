"""ASR adapters: DashScope realtime-style + OpenAI Whisper file API."""
from __future__ import annotations

import os
import tempfile
from typing import Optional

import dashscope
from dashscope.audio.asr import Recognition

from . import audio as audio_util


class RealTimeASR:
    """Record from mic (VAD) then recognize via DashScope paraformer."""

    def __init__(
        self,
        rate: int = 16000,
        channel: int = 1,
        device: Optional[int] = None,
        api_key: Optional[str] = None,
    ):
        self.rate = rate
        self.channel = channel
        self.device = device
        if api_key:
            dashscope.api_key = api_key

    def asr(
        self,
        model: str = "paraformer-realtime-v2",
        save_path: Optional[str] = None,
        semantic_punctuation_enabled: bool = False,
        max_sentence_silence: int = 1500,
        **kwargs,
    ) -> str:
        try:
            wav_path = audio_util.record_to_wav(
                path=save_path,
                rate=self.rate,
                channels=self.channel,
                device=self.device,
                silence_seconds=max(0.6, max_sentence_silence / 1000.0),
            )
        except Exception:
            # No mic / PortAudio — text chat via llm_chat_gui instead
            return ""
        try:
            recognition = Recognition(
                model=model,
                format="wav",
                sample_rate=self.rate,
                callback=None,
                semantic_punctuation_enabled=semantic_punctuation_enabled,
            )
            result = recognition.call(wav_path)
            if result is None:
                return ""
            # dashscope RecognitionResult
            text = ""
            try:
                text = result.get_sentence()  # type: ignore[attr-defined]
                if isinstance(text, list):
                    text = "".join(
                        (s.get("text", "") if isinstance(s, dict) else str(s)) for s in text
                    )
            except Exception:
                pass
            if not text:
                try:
                    output = getattr(result, "output", None) or result.get("output")  # type: ignore
                    if isinstance(output, dict):
                        sentence = output.get("sentence") or output.get("text") or ""
                        if isinstance(sentence, list):
                            text = "".join(
                                (s.get("text", "") if isinstance(s, dict) else str(s))
                                for s in sentence
                            )
                        else:
                            text = str(sentence)
                    elif isinstance(output, str):
                        text = output
                except Exception:
                    text = str(result)
            return (text or "").strip()
        finally:
            if save_path is None and wav_path and os.path.isfile(wav_path):
                try:
                    os.remove(wav_path)
                except OSError:
                    pass


class RealTimeOpenAIASR:
    """
    x86-friendly OpenAI ASR: record with VAD, then Whisper / gpt-4o-transcribe.
    (Native board uses OpenAI Realtime WebSocket; file API is more reliable on VMs.)
    """

    def __init__(
        self,
        rate: int = 16000,
        channel: int = 1,
        device: Optional[int] = None,
        realtime_model: str = "gpt-4o-mini-transcribe",
        stream_output: bool = False,
        api_key: Optional[str] = None,
        base_url: Optional[str] = None,
    ):
        from openai import OpenAI

        self.rate = rate
        self.channel = channel
        self.device = device
        self.model = realtime_model
        self.stream_output = stream_output
        self.language = None
        key = api_key or os.environ.get("OPENAI_API_KEY") or "EMPTY"
        self.client = OpenAI(api_key=key, base_url=base_url)

    def update_session(
        self,
        model: Optional[str] = None,
        language: Optional[str] = None,
        **kwargs,
    ):
        if model:
            # map realtime names to file transcription models when needed
            alias = {
                "gpt-realtime-whisper": "whisper-1",
                "gpt-realtime-1.5": "gpt-4o-mini-transcribe",
            }
            self.model = alias.get(model, model)
        if language:
            self.language = language

    def config_session(self, *args, **kwargs):
        return self.update_session(*args, **kwargs)

    def asr(self, save_path: Optional[str] = None, **kwargs) -> str:
        try:
            wav_path = audio_util.record_to_wav(
                path=save_path,
                rate=self.rate,
                channels=self.channel,
                device=self.device,
            )
        except Exception:
            return ""
        try:
            with open(wav_path, "rb") as f:
                params = {"model": self.model, "file": f}
                if self.language:
                    params["language"] = self.language
                result = self.client.audio.transcriptions.create(**params)
            text = getattr(result, "text", None) or str(result)
            return (text or "").strip()
        except Exception:
            return ""
        finally:
            if save_path is None and wav_path and os.path.isfile(wav_path):
                try:
                    os.remove(wav_path)
                except OSError:
                    pass

    def close(self):
        pass


class OfflineRealTimeASR:
    """Offline ASR via sherpa-onnx when installed; otherwise file path echo helper."""

    def __init__(self, sherpa=None, **kwargs):
        self.sherpa = sherpa
        self.kwargs = kwargs
        self._recognizer = None
        if sherpa is not None:
            # optional: user can pass recognizer factory kwargs later
            pass

    def asr(self, wav_path: str, **kwargs) -> str:
        if not os.path.isfile(wav_path):
            raise FileNotFoundError(wav_path)
        if self.sherpa is None:
            raise RuntimeError(
                "OfflineRealTimeASR needs sherpa_onnx. "
                "Pass sherpa=sherpa_onnx after installing models, "
                "or use RealTimeASR / RealTimeOpenAIASR on x86."
            )
        raise NotImplementedError(
            "Wire your sherpa_onnx OfflineRecognizer here, or use cloud RealTimeASR."
        )

    def punctuation(self, text: str) -> str:
        return text

    def voice_save(self, *args, **kwargs):
        pass
