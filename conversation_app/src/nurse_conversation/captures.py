"""Recent camera frames kept in memory so the Web UI can show what the model saw."""

from collections import OrderedDict
from uuid import uuid4

KEEP = 10


class CaptureLog:
    def __init__(self) -> None:
        self._frames: OrderedDict[str, bytes] = OrderedDict()

    def put(self, jpeg: bytes) -> str:
        capture_id = uuid4().hex
        self._frames[capture_id] = jpeg
        while len(self._frames) > KEEP:
            self._frames.popitem(last=False)
        return capture_id

    def get(self, capture_id: str) -> bytes | None:
        return self._frames.get(capture_id)
