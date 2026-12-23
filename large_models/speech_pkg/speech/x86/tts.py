"""TTS adapters: DashScope Sambert/CosyVoice + OpenAI TTS."""
from __future__ import annotations

import os
import tempfile
from typing import Optional

import dashscope

from . import audio as audio_util


class RealTimeTTS:
    """DashScope TTS compatible with tts_demo.py signatures."""

    def __init__(
        self,
        samplerate: int = 16000,
        channels: int = 1,
        device: Optional[int] = None,
        api_key: Optional[str] = None,
        log=None,
        **kwargs,
    ):
        self.samplerate = samplerate
        self.channels = channels
        self.device = device
        self.log = log
        if api_key:
            dashscope.api_key = api_key

    def tts(
        self,
        text: str,
        model: str = "sambert-zhiming-v1",
        voice: Optional[str] = None,
        save_path: Optional[str] = None,
        play: bool = True,
        block: bool = True,
        **kwargs,
    ) -> Optional[str]:
        if not text:
            return None

        # CosyVoice (tts_v2) when model name suggests it or voice provided for cosy
        use_v2 = model.startswith("cosyvoice") or (voice and "long" in str(voice))
        out_path = save_path
        tmp = None
        if out_path is None and play:
            fd, tmp = tempfile.mkstemp(suffix=".wav")
            os.close(fd)
            out_path = tmp

        try:
            if use_v2:
                from dashscope.audio.tts_v2 import SpeechSynthesizer as SynthV2

                synthesizer = SynthV2(model=model, voice=voice or "longcheng_v2")
                audio = synthesizer.call(text)
                if out_path and audio:
                    with open(out_path, "wb") as f:
                        f.write(audio)
            else:
                from dashscope.audio.tts import SpeechSynthesizer

                result = SpeechSynthesizer.call(model=model, text=text, sample_rate=self.samplerate)
                audio = None
                if hasattr(result, "get_audio_data"):
                    audio = result.get_audio_data()
                elif getattr(result, "output", None) is not None:
                    audio = getattr(result.output, "audio", None) or result.output
                if audio is None:
                    # older SDK: result may be binary-ish
                    audio = getattr(result, "audio", None)
                if out_path and audio:
                    data = audio if isinstance(audio, (bytes, bytearray)) else bytes(audio)
                    with open(out_path, "wb") as f:
                        f.write(data)

            if play and out_path and os.path.isfile(out_path):
                try:
                    audio_util.play_audio(out_path, block=block)
                except Exception:
                    pass
            return out_path if save_path else None
        except Exception:
            # Cloud TTS failure must not tear down chat nodes
            return None
        finally:
            if tmp and os.path.isfile(tmp) and save_path is None:
                try:
                    if play:
                        os.remove(tmp)
                except OSError:
                    pass


class RealTimeOpenAITTS:
    def __init__(
        self,
        api_key: Optional[str] = None,
        base_url: Optional[str] = None,
        log=None,
        **kwargs,
    ):
        from openai import OpenAI

        self.log = log
        key = api_key or os.environ.get("OPENAI_API_KEY") or "EMPTY"
        self.client = OpenAI(api_key=key, base_url=base_url)

    def tts(
        self,
        text: str,
        model: str = "tts-1",
        voice: str = "alloy",
        speed: float = 1.0,
        instructions: Optional[str] = None,
        play: bool = True,
        block: bool = True,
        **kwargs,
    ):
        fd, path = tempfile.mkstemp(suffix=".mp3")
        os.close(fd)
        try:
            params = {
                "model": model,
                "voice": voice,
                "input": text,
                "speed": speed,
            }
            # instructions only for gpt-4o-mini-tts family
            if instructions and "gpt-4o" in model:
                params["instructions"] = instructions
            with self.client.audio.speech.with_streaming_response.create(**params) as resp:
                resp.stream_to_file(path)
            if play:
                try:
                    audio_util.play_audio(path, block=block)
                except Exception:
                    pass
        except Exception:
            return
        finally:
            try:
                os.remove(path)
            except OSError:
                pass

    def save_audio(
        self,
        text: str,
        model: str = "tts-1",
        voice: str = "alloy",
        speed: float = 1.0,
        instructions: Optional[str] = None,
        audio_format: str = "wav",
        save_path: str = "./tts_audio.wav",
        **kwargs,
    ) -> str:
        params = {
            "model": model,
            "voice": voice,
            "input": text,
            "speed": speed,
            "response_format": "wav" if audio_format == "wav" else audio_format,
        }
        if instructions and "gpt-4o" in model:
            params["instructions"] = instructions
        os.makedirs(os.path.dirname(os.path.abspath(save_path)) or ".", exist_ok=True)
        with self.client.audio.speech.with_streaming_response.create(**params) as resp:
            resp.stream_to_file(save_path)
        return save_path

    def stream_and_play(self, *args, **kwargs):
        return self.tts(*args, **kwargs)

    def stream_audio_playback(self, *args, **kwargs):
        return self.tts(*args, **kwargs)


class OfflineRealTimeTTS:
    """Thin wrapper around sherpa_onnx offline TTS when provided by caller."""

    def __init__(self, sherpa=None, provider: str = "cpu", debug: int = 0, log=None, **kwargs):
        self.sherpa = sherpa
        self.provider = provider
        self.debug = debug
        self.log = log
        self.kwargs = kwargs
        self._tts = None
        if sherpa is None:
            return
        # Build OfflineTts config from kwargs commonly used in offline_tts_demo
        try:
            OfflineTts = sherpa.OfflineTts
            OfflineTtsConfig = sherpa.OfflineTtsConfig
            OfflineTtsModelConfig = sherpa.OfflineTtsModelConfig
            model_cfg = {}
            if "vits_model" in kwargs:
                Vits = sherpa.OfflineTtsVitsModelConfig
                model_cfg["vits"] = Vits(
                    model=kwargs.get("vits_model"),
                    lexicon=kwargs.get("vits_lexicon", ""),
                    tokens=kwargs.get("vits_tokens", ""),
                )
            if "matcha_acoustic_model" in kwargs:
                Matcha = sherpa.OfflineTtsMatchaModelConfig
                model_cfg["matcha"] = Matcha(
                    acoustic_model=kwargs.get("matcha_acoustic_model"),
                    vocoder=kwargs.get("matcha_vocoder"),
                    lexicon=kwargs.get("matcha_lexicon", ""),
                    tokens=kwargs.get("matcha_tokens", ""),
                )
            cfg = OfflineTtsConfig(
                model=OfflineTtsModelConfig(provider=provider, debug=debug, **model_cfg),
                rule_fsts=kwargs.get("tts_rule_fsts", ""),
            )
            self._tts = OfflineTts(cfg)
        except Exception as exc:
            raise RuntimeError(f"failed to init OfflineRealTimeTTS: {exc}") from exc

    def tts(
        self,
        text: str,
        sid: int = 0,
        speed: float = 1.0,
        save_path: Optional[str] = None,
        play: bool = True,
        block: bool = True,
        enable_log: bool = False,
        **kwargs,
    ):
        if self._tts is None:
            raise RuntimeError("OfflineRealTimeTTS requires sherpa_onnx models")
        audio = self._tts.generate(text, sid=sid, speed=speed)
        path = save_path
        tmp = None
        if path is None:
            fd, tmp = tempfile.mkstemp(suffix=".wav")
            os.close(fd)
            path = tmp
        try:
            import numpy as np
            import wave

            samples = np.asarray(audio.samples, dtype=np.float32)
            pcm = np.clip(samples, -1, 1)
            pcm16 = (pcm * 32767).astype(np.int16)
            with wave.open(path, "wb") as wf:
                wf.setnchannels(1)
                wf.setsampwidth(2)
                wf.setframerate(int(audio.sample_rate))
                wf.writeframes(pcm16.tobytes())
            if play:
                audio_util.play_audio(path, block=block)
            return path if save_path else None
        finally:
            if tmp and os.path.isfile(tmp):
                try:
                    os.remove(tmp)
                except OSError:
                    pass

    def stop(self):
        pass

    def voice_save(self, *args, **kwargs):
        pass
