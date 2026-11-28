"""Requests for human help and their acknowledgement.  Core: no I/O of its own."""

from dataclasses import asdict
import time
from uuid import uuid4

from .events import CaregiverCalled, CaregiverAcknowledged
from .event_bus import EventBus
from .ports import CaregiverCall, CaregiverPort, CaregiverUnreachable, Inject


class AssistanceDesk:
    """Owns open caregiver calls for this run.

    call(reason, urgency):
      create a CaregiverCall (uuid4 hex id, time.time()), await port.notify().
      On CaregiverUnreachable publish CaregiverCalled(delivered=False,
      message=str(exc)) and return {"status": "not_delivered", "call_id",
      "message"} so the model tells the user to use the bedside call button.
      Otherwise publish CaregiverCalled(delivered=True, message="") and return
      {"status": "delivered", "call_id"}. The call stays open in both cases:
      the Web UI banner is a second channel to staff in the room.

    acknowledge(call_id):
      boundary input from the Web UI. Unknown or already acknowledged id ->
      {"status": "unknown"}. Otherwise close it, publish
      CaregiverAcknowledged, inject("护理人员已收到呼叫：<reason>", True) and
      return {"status": "acknowledged"}.

    open_calls(): open calls as dicts (asdict of CaregiverCall plus
      `delivered`), oldest first, for the UI snapshot.
    """

    def __init__(self, port: CaregiverPort, bus: EventBus, inject: Inject) -> None:
        self.port, self.bus, self.inject = port, bus, inject
        self.calls = {}

    async def call(self, reason: str, urgency: str) -> dict:
        call = CaregiverCall(uuid4().hex, reason, urgency, time.time())
        try:
            await self.port.notify(call)
        except CaregiverUnreachable as exc:
            delivered, message = False, str(exc)
            result = {"status": "not_delivered", "message": message}
        else:
            delivered, message = True, ""
            result = {"status": "delivered"}
        self.calls[call.call_id] = dict(asdict(call), delivered=delivered)
        self.bus.publish(CaregiverCalled(call.call_id, reason, urgency, delivered, message))
        return dict(result, call_id=call.call_id)

    async def acknowledge(self, call_id: str) -> dict:
        call = self.calls.pop(call_id, None)
        if call is None:
            return {"status": "unknown"}
        self.bus.publish(CaregiverAcknowledged(call_id))
        await self.inject(f"护理人员已收到呼叫：{call['reason']}", True)
        return {"status": "acknowledged"}

    def open_calls(self) -> list[dict]:
        return sorted(self.calls.values(), key=lambda call: call["created_at"])
