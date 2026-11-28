"""In-process publish/subscribe on the asyncio loop."""

import asyncio

from .events import Event


class EventBus:
    """Fan-out of events to independent subscribers.

    `publish` never blocks: each subscriber owns an unbounded queue. It must be
    called on the event loop thread; adapter threads hand events over with
    `loop.call_soon_threadsafe(bus.publish, event)`.
    """

    def __init__(self) -> None:
        self._queues: set[asyncio.Queue[Event]] = set()

    def publish(self, event: Event) -> None:
        for queue in self._queues:
            queue.put_nowait(event)

    def subscribe(self) -> asyncio.Queue[Event]:
        queue: asyncio.Queue[Event] = asyncio.Queue()
        self._queues.add(queue)
        return queue

    def unsubscribe(self, queue: asyncio.Queue[Event]) -> None:
        self._queues.discard(queue)
