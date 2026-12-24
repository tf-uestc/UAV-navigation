"""Shared request, transport and response boundary. Credentials never enter receipts."""

import base64
from dataclasses import dataclass
import os

import cv2
import requests

API = "https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions"


def image(array):
    ok, buf = cv2.imencode(".jpg", array, [cv2.IMWRITE_JPEG_QUALITY, 88])
    if not ok:
        raise ValueError("JPEG encoding failed")
    data = base64.b64encode(buf).decode()
    return dict(type="image_url", image_url=dict(url="data:image/jpeg;base64," + data))


@dataclass(frozen=True)
class Reply:
    content: str
    usage: dict
    request_id: str

    @classmethod
    def decode(cls, response):
        response.raise_for_status()
        data = response.json()
        return cls(data["choices"][0]["message"]["content"], data.get("usage"), data.get("id"))

    def record(self):
        return dict(reply=self.content, usage=self.usage, request_id=self.request_id)


def request(model, messages, max_tokens):
    return dict(
        model=model,
        messages=messages,
        modalities=["text"],
        reasoning_effort="none",
        response_format=dict(type="json_object"),
        max_tokens=max_tokens,
        stream=False,
    )


def send(payload, post=None):
    return (post or requests.post)(
        API, headers={"Authorization": "Bearer " + os.environ["VLM_API_KEY"]}, json=payload, timeout=(6, 65)
    )
