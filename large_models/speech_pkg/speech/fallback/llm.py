"""LLM / VLLM clients (OpenAI-compatible + Ollama)."""
from __future__ import annotations

import base64
import io
import json
from typing import Any, Dict, List, Optional, Tuple

from openai import OpenAI

# agent_process 约定： (text, (tool_call_id, name, args_dict) | None)
ToolsResult = Tuple[str, Optional[Tuple[str, str, Any]]]


class OpenAIAPI:
    def __init__(self, api_key: str, base_url: str):
        # Allow empty key at construct time (config may fill later / text-GUI path).
        self.api_key = api_key or None
        self.base_url = base_url
        self.client = OpenAI(api_key=self.api_key or "EMPTY", base_url=base_url)
        self._tools: List[Any] = []
        self._tool_defs: List[Any] = []
        self._tool_messages: List[Dict[str, Any]] = []
        self._tool_model: str = ""
        self._tool_enable_search: bool = False
        self._tool_enable_think: bool = False

    def _apply_extra_body(
        self,
        params: Dict[str, Any],
        enable_search: bool = False,
        enable_think: bool = False,
        extra: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        body = dict(params.get("extra_body") or {})
        if enable_search:
            body["enable_search"] = True
        if enable_think:
            body["enable_thinking"] = True
        if extra:
            body.update(extra)
        if body:
            params["extra_body"] = body
        return params

    def llm_origin(self, params: Dict[str, Any]):
        return self.client.chat.completions.create(**params)

    def vllm_origin(self, params: Dict[str, Any]):
        return self.client.chat.completions.create(**params)

    def llm(
        self,
        query: str,
        prompt: str = "",
        model: str = "qwen-max",
        enable_search: bool = False,
        enable_think: bool = False,
        **kwargs,
    ) -> str:
        messages: List[Dict[str, str]] = []
        if prompt:
            messages.append({"role": "system", "content": prompt})
        messages.append({"role": "user", "content": query})
        params: Dict[str, Any] = {"model": model, "messages": messages}
        params.update(kwargs)
        self._apply_extra_body(params, enable_search=enable_search, enable_think=enable_think)
        completion = self.llm_origin(params)
        return (completion.choices[0].message.content or "").strip()

    def llm_multi_turn(
        self,
        messages: List[Dict[str, Any]],
        model: str = "qwen-max",
        enable_search: bool = False,
        enable_think: bool = False,
        **kwargs,
    ) -> str:
        params: Dict[str, Any] = {"model": model, "messages": messages}
        params.update(kwargs)
        self._apply_extra_body(params, enable_search=enable_search, enable_think=enable_think)
        completion = self.llm_origin(params)
        return (completion.choices[0].message.content or "").strip()

    @staticmethod
    def _image_to_data_url(image) -> str:
        if isinstance(image, str):
            with open(image, "rb") as f:
                data = f.read()
            return "data:image/jpeg;base64," + base64.b64encode(data).decode("utf-8")
        if isinstance(image, (bytes, bytearray)):
            return "data:image/jpeg;base64," + base64.b64encode(image).decode("utf-8")
        try:
            import cv2
            import numpy as np

            if isinstance(image, np.ndarray):
                ok, buf = cv2.imencode(".jpg", image)
                if not ok:
                    raise ValueError("cv2.imencode failed")
                return "data:image/jpeg;base64," + base64.b64encode(buf.tobytes()).decode("utf-8")
        except Exception:
            pass
        try:
            from PIL import Image

            if isinstance(image, Image.Image):
                bio = io.BytesIO()
                image.save(bio, format="JPEG")
                return "data:image/jpeg;base64," + base64.b64encode(bio.getvalue()).decode("utf-8")
        except Exception:
            pass
        raise TypeError(f"unsupported image type: {type(image)}")

    def vllm(
        self,
        query: str,
        image,
        prompt: str = "",
        model: str = "qwen-vl-max-latest",
        **kwargs,
    ) -> str:
        content: List[Dict[str, Any]] = [{"type": "text", "text": query}]
        if image is not None:
            content.append(
                {
                    "type": "image_url",
                    "image_url": {"url": self._image_to_data_url(image)},
                }
            )
        messages: List[Dict[str, Any]] = []
        if prompt:
            messages.append({"role": "system", "content": prompt})
        messages.append({"role": "user", "content": content})
        params: Dict[str, Any] = {"model": model, "messages": messages}
        params.update(kwargs)
        completion = self.vllm_origin(params)
        return (completion.choices[0].message.content or "").strip()

    def vllm_multi_turn(
        self,
        messages: List[Dict[str, Any]],
        model: str = "qwen-vl-max-latest",
        **kwargs,
    ) -> str:
        params: Dict[str, Any] = {"model": model, "messages": messages}
        params.update(kwargs)
        completion = self.vllm_origin(params)
        return (completion.choices[0].message.content or "").strip()

    def reset_tools(self):
        self._tools = []
        self._tool_defs = []
        self._tool_messages = []
        self._tool_model = ""

    @staticmethod
    def _assistant_message_dict(message) -> Dict[str, Any]:
        data: Dict[str, Any] = {
            "role": "assistant",
            "content": message.content,
        }
        tool_calls = getattr(message, "tool_calls", None) or []
        if tool_calls:
            data["tool_calls"] = [
                {
                    "id": tc.id,
                    "type": getattr(tc, "type", None) or "function",
                    "function": {
                        "name": tc.function.name,
                        "arguments": tc.function.arguments or "{}",
                    },
                }
                for tc in tool_calls
            ]
        return data

    @staticmethod
    def _parse_tools_completion(completion) -> ToolsResult:
        message = completion.choices[0].message
        content = (message.content or "").strip()
        tool_calls = getattr(message, "tool_calls", None) or []
        if not tool_calls:
            return content, None
        tc = tool_calls[0]
        try:
            args = json.loads(tc.function.arguments or "{}")
        except Exception:
            args = {"raw": tc.function.arguments}
        return content, (tc.id, tc.function.name, args)

    def llm_tools(
        self,
        query: str,
        prompt: str,
        model: str,
        tools: List[Any],
        enable_search: bool = False,
        enable_think: bool = False,
        **kwargs,
    ) -> ToolsResult:
        messages: List[Dict[str, Any]] = []
        if prompt:
            messages.append({"role": "system", "content": prompt})
        messages.append({"role": "user", "content": query})
        self._tool_model = model
        self._tool_defs = list(tools or [])
        self._tool_messages = messages
        self._tool_enable_search = bool(enable_search)
        self._tool_enable_think = bool(enable_think)
        params: Dict[str, Any] = {
            "model": model,
            "messages": messages,
            "tools": self._tool_defs,
            "tool_choice": "auto",
        }
        params.update(kwargs)
        self._apply_extra_body(
            params,
            enable_search=self._tool_enable_search,
            enable_think=self._tool_enable_think,
        )
        completion = self.llm_origin(params)
        self._tool_messages.append(
            self._assistant_message_dict(completion.choices[0].message)
        )
        return self._parse_tools_completion(completion)

    def llm_tools_result(self, tool_call_id, result_data="", **kwargs) -> ToolsResult:
        """Continue a tool-calling turn. agent_process 传 (tool_call_id, result_data)."""
        if not self._tool_messages:
            raise ValueError("llm_tools_result called before llm_tools")
        self._tool_messages.append(
            {
                "role": "tool",
                "tool_call_id": str(tool_call_id),
                "content": result_data if isinstance(result_data, str) else json.dumps(
                    result_data, ensure_ascii=False
                ),
            }
        )
        params: Dict[str, Any] = {
            "model": self._tool_model or kwargs.pop("model", "qwen-max"),
            "messages": self._tool_messages,
            "tools": self._tool_defs,
            "tool_choice": "auto",
        }
        params.update(kwargs)
        self._apply_extra_body(
            params,
            enable_search=self._tool_enable_search,
            enable_think=self._tool_enable_think,
        )
        completion = self.llm_origin(params)
        self._tool_messages.append(
            self._assistant_message_dict(completion.choices[0].message)
        )
        return self._parse_tools_completion(completion)

    def asr(self, *args, **kwargs):
        raise NotImplementedError("use speech.RealTimeASR / RealTimeOpenAIASR")

    def data_process(self, data, img_w, img_h):
        """Convert Qwen-VL 0–1000 box coords to pixel xyxy (matches native speech.so)."""
        def _conv(v, dim):
            n = int(v) * int(dim)
            return n // 999 if n >= 0 else -((-n) // 999)

        return [
            _conv(data[0], img_w),
            _conv(data[1], img_h),
            _conv(data[2], img_w),
            _conv(data[3], img_h),
        ]


class OllamaAPI(OpenAIAPI):
    def __init__(self, host: str = "http://localhost:11434"):
        base = host.rstrip("/")
        if not base.endswith("/v1"):
            base = base + "/v1"
        super().__init__(api_key="ollama", base_url=base)
