import os
import dashscope
from pathlib import Path

offline_llm = 'qwen3:1.7b'
if os.environ["ASR_LANGUAGE"] == 'Chinese':
    offline_asr = 'sherpa-onnx-streaming-zipformer-zh-xlarge-int8-2025-06-30'
    offline_tts = 'matcha-icefall-zh-baker'
else:
    offline_asr = 'sherpa-onnx-streaming-zipformer-en-2023-06-21'
    offline_tts = 'vits-ljs'

offline_tts_speaker = 100
offline_punct_model = 'sherpa-onnx-punct-ct-transformer-zh-en-vocab272727-2024-04-12'
ollama_host = 'http://localhost:11434'
sherpa_onnx_path = os.path.join(Path.home(), 'third_party/sherpa-onnx')

###

###Only in China###
# 阶跃星辰key
stepfun_api_key = ''
stepfun_base_url = 'https://api.stepfun.com/v1'
stepfun_llm_model = ''
stepfun_vllm_model = 'step-1o-turbo-vision'

# 阿里云key
aliyun_api_key = ''
aliyun_base_url = 'https://dashscope.aliyuncs.com/compatible-mode/v1'
aliyun_llm_model = 'qwen3.7-max'
aliyun_vllm_model = 'qwen3.7-plus'
aliyun_tts_model = 'sambert-zhinan-v1'
aliyun_ASR_MODEl = 'paraformer-realtime-v2'
aliyun_voice_model = ''

######

###Internationally###
vllm_api_key = ''
vllm_base_url = 'https://openrouter.ai/api/v1'
vllm_model = 'qwen/qwen2.5-vl-72b-instruct'

llm_api_key = ''
llm_base_url = 'https://api.openai.com/v1'
llm_model = 'gpt-4o-mini'
openai_vllm_model = 'gpt-4o'
openai_tts_model = 'tts-1'
openai_asr_model = 'whisper-1'
openai_voice_model = 'onyx'
######

if os.environ["ASR_LANGUAGE"] == 'Chinese':

    api_key = aliyun_api_key
    dashscope.api_key = aliyun_api_key
    base_url = aliyun_base_url
    asr_model = aliyun_ASR_MODEl
    tts_model = aliyun_tts_model
    voice_model = aliyun_voice_model
    llm_model = aliyun_llm_model
    vllm_model = aliyun_vllm_model
else:
    api_key = llm_api_key
    os.environ["OPENAI_API_KEY"] = api_key
    base_url = llm_base_url
    asr_model = openai_asr_model
    tts_model = openai_tts_model
    voice_model = openai_voice_model

code_path = os.path.abspath(os.path.split(os.path.realpath(__file__))[0])

if os.environ["ASR_LANGUAGE"] == 'Chinese':
    audio_path = os.path.join(code_path, 'resources/audio')
else:

    audio_path = os.path.join(code_path, 'resources/audio/en')

recording_audio_path = os.path.join(audio_path, 'recording.wav')

tts_audio_path = os.path.join(audio_path, "tts_audio.wav")

start_audio_path = os.path.join(audio_path, "start_audio.wav")

wakeup_audio_path = os.path.join(audio_path, "wakeup.wav")

error_audio_path = os.path.join(audio_path, "error.wav")

no_voice_audio_path = os.path.join(audio_path, "no_voice.wav")

dong_audio_path = os.path.join(audio_path, "dong.wav")

record_finish_audio_path = os.path.join(audio_path, "record_finish.wav")

start_track_audio_path = os.path.join(audio_path, "start_track.wav")

track_fail_audio_path = os.path.join(audio_path, "track_fail.wav")
