"""In-process publish/subscribe on the asyncio loop."""

import asyncio
from collections.abc import Callable

from .events import Event


class EventBus:
    def __init__(self) -> None:
        self._listeners: set[Callable[[Event], None]] = set()

    def publish(self, event: Event) -> None:
        for listener in self._listeners:
            listener(event)

    def add_listener(self, listener: Callable[[Event], None]) -> None:
        self._listeners.add(listener)

    def remove_listener(self, listener: Callable[[Event], None]) -> None:
        self._listeners.discard(listener)

    def subscribe(self) -> asyncio.Queue[Event]:
        queue: asyncio.Queue[Event] = asyncio.Queue()
        self.add_listener(queue.put_nowait)
        return queue

    def unsubscribe(self, queue: asyncio.Queue[Event]) -> None:
        self.remove_listener(queue.put_nowait)
