# speech

语音 / 大模型辅助库。

## 安装

```bash
cd ~/large_models/speech_pkg
pip3 install --user -e .
# x86 额外依赖（录音 / VAD / 播音）
pip3 install --user sounddevice soundfile webrtcvad
```

## 平台说明

| 平台 | 后端 |
|------|------|
| Jetson / Raspberry Pi (ARM) | 将对应目录下的 `speech.so` 复制到 `speech/` 后 `pip3 install .` |
| x86_64 PC / 虚拟机 | 自动使用纯 Python 适配层 `speech/x86/`（OpenAI / DashScope / Ollama） |

ARM 板子安装示例：

```bash
# 按系统选择其一
cp speech/jetson_orin/speech.so speech/
# cp speech/rpi5/speech.so speech/
pip3 install .
```

## x86 适配覆盖

- `OpenAIAPI` / `OllamaAPI`：LLM / VLLM / tools
- `RealTimeASR`：麦克风 VAD 录音 + DashScope paraformer
- `RealTimeTTS`：DashScope sambert / cosyvoice + 本地播放
- `RealTimeOpenAIASR`：录音 + Whisper / gpt-4o-transcribe
- `RealTimeOpenAITTS`：OpenAI TTS
- `play_audio` / `set_volume`
- `awake.WonderEchoPro` / `CircleMic`（需串口硬件）
离线 `OfflineRealTimeASR/TTS` 需自行安装 `sherpa-onnx` 与模型。

