"""Correlate response.create, server-assigned IDs and terminal WebSocket events."""

from collections import deque
import json
import re

from . import current, link, model


def code(value):
    if isinstance(value, int) or isinstance(value, str) and re.fullmatch(r"[\w.-]{1,80}", value):
        return value
    return None


def tool_fields(item):
    fields = {"call_id": item.get("call_id"), "name": item.get("name"),
              "status": code(item.get("status")) or "unknown"}
    try:
        fields["arguments"] = json.loads(item["arguments"])
    except (KeyError, TypeError, ValueError, RecursionError):
        fields["invalid_arguments"] = True
    return fields


class Responses:
    def __init__(self):
        self.pending = deque()
        self.responses = {}

    def start(self, trigger):
        self.pending.append(model("chat", trigger=trigger))

    def created(self, response_id, *, only_terminal=False):
        request = self.pending.popleft() if self.pending else model(
            "chat", trigger="server", missing_request=True, missing_start=only_terminal,
        )
        self.responses[response_id] = request
        link(response_id, request)
        if len(self.responses) > 512:
            del self.responses[next(iter(self.responses))]
        return request

    def done(self, response, *, observed=False):
        response_id = response.get("id")
        request = self.responses.get(response_id) or self.created(response_id, only_terminal=True)
        if not request.log:
            return request
        details = response.get("status_details")
        fields = dict(response_id=response_id, status=code(response.get("status")) or "unknown")
        if isinstance(details, dict):
            fields["reason"] = code(details.get("reason") or details.get("type"))
            if isinstance(error := details.get("error"), dict):
                fields["error"] = code(error.get("code") or error.get("type"))
        for item in response.get("output") or ():
            if isinstance(item, dict) and item.get("type") == "function_call":
                fields.setdefault("tools", []).append(tool_fields(item))
            elif isinstance(item, dict) and item.get("type") == "message" and item.get("role") == "assistant":
                for part in item.get("content") or ():
                    if isinstance(part, dict) and part.get("type") in {"text", "audio", "output_text", "output_audio"}:
                        text = part.get("text") or part.get("transcript")
                        if isinstance(text, str):
                            fields.setdefault("text", []).append(text)
        fields["observed_output"] = bool(observed or fields.get("tools") or fields.get("text"))
        if request in request.log.active:
            request.finish(**fields)
        else:
            request.log.write("late_response", **request.refs, **fields)
        return request

    def ignored(self, response_id, event):
        request = self.responses.get(response_id)
        if not request or not request.log:
            return
        kind = event.get("type")
        item = event.get("item", {})
        if kind == "response.function_call_arguments.done" or (
            kind == "response.output_item.done" and item.get("type") == "function_call"
        ):
            request.log.write("provider_tool_ignored", response_id=response_id,
                              **{**request.refs, **tool_fields(item or event)})
        elif kind in {"response.text.done", "response.audio_transcript.done"}:
            request.log.write("late_output", **request.refs, response_id=response_id,
                              text=event.get("text") or event.get("transcript"))

    def error(self, error):
        reason = code(error.get("code")) if isinstance(error, dict) else None
        if self.pending:
            self.pending.popleft().finish(status="failed", error=reason)
        elif log := current.get():
            log.write("provider_error", error=reason)

    def interrupt(self, status):
        for request in self.pending:
            request.finish(status=status)
        self.pending.clear()
        for request in reversed(self.responses.values()):
            request.finish(status=status)
        if log := current.get():
            for call in log.calls.values():
                call.finish(status=status)
            log.calls.clear()
