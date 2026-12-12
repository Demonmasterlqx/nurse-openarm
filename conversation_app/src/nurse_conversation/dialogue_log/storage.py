"""One append-only writer per session. No filesystem work on the event loop."""

import asyncio
from datetime import UTC, datetime
import json
import logging
import os
from queue import Empty, Full, Queue
import re
from threading import Event, Thread
from time import monotonic
from uuid import uuid4

from .privacy import clean

LOG = logging.getLogger(__name__)
FILENAME = re.compile(r"dialogue-[0-9a-f]{32}-\d+\.jsonl")
ROTATE_BYTES = 16 * 1024 * 1024
RESCAN_SECONDS = 5


def disk_bytes(directory):
    with os.scandir(directory) as entries:
        return sum(entry.stat(follow_symlinks=False).st_size for entry in entries
                   if FILENAME.fullmatch(entry.name) and entry.is_file(follow_symlinks=False))


class Writer:
    def __init__(self, directory, credentials):
        self.directory, self.credentials = directory, credentials
        self.session_id = uuid4().hex
        self.total = None
        self.error = False
        self.lost = 0
        self.queue = Queue(4096)
        self.closing = Event()
        self.thread = Thread(target=self._run, name="dialogue-log", daemon=True)
        self.thread.start()

    def snapshot(self):
        return {"bytes": self.total, "error": self.error, "lost": self.lost}

    def put(self, kind, fields):
        row = (datetime.now(UTC).isoformat(timespec="milliseconds"), kind, fields)
        try:
            self.queue.put_nowait(row)
        except Full:
            self.lost += 1
            if self.lost == 1:
                LOG.error("Dialogue log queue full; records lost")

    def _encode(self, row):
        timestamp, kind, fields = row
        data = {"ts": timestamp, "session_id": self.session_id, "event": kind,
                **clean(fields, self.credentials)}
        return (json.dumps(data, ensure_ascii=False, separators=(",", ":")) + "\n").encode(
            "utf-8", "backslashreplace"
        )

    def _run(self):
        part = size = rescan = reported_lost = next_loss_report = 0
        stream = line = None
        while True:
            try:
                if monotonic() >= rescan:
                    self.directory.mkdir(mode=0o700, parents=True, exist_ok=True)
                    self.total = disk_bytes(self.directory)
                    rescan = monotonic() + RESCAN_SECONDS
                if line is None and self.lost > reported_lost and monotonic() >= next_loss_report:
                    reported_lost = self.lost
                    next_loss_report = monotonic() + 1
                    line = self._encode((datetime.now(UTC).isoformat(timespec="milliseconds"),
                                         "storage_loss", {"lost": reported_lost}))
                if line is None:
                    if self.closing.is_set() and self.queue.empty():
                        break
                    try:
                        row = self.queue.get(timeout=max(0, rescan - monotonic()))
                    except Empty:
                        continue
                    if row is None:
                        break
                    try:
                        line = self._encode(row)
                    except (ValueError, RecursionError):
                        self.lost += 1
                        LOG.error("Cannot encode dialogue record; record lost")
                        continue
                if stream is None or size + len(line) > ROTATE_BYTES:
                    if stream:
                        stream.close()
                        stream = None
                    part += 1
                    path = self.directory / f"dialogue-{self.session_id}-{part:05d}.jsonl"
                    descriptor = os.open(path, os.O_CREAT | os.O_EXCL | os.O_WRONLY | os.O_APPEND, 0o600)
                    stream = os.fdopen(descriptor, "wb", buffering=0)
                    size = 0
                written = stream.write(line)
                if written != len(line):
                    os.ftruncate(stream.fileno(), size)
                    raise OSError("short write")
                size += written
                self.total += written
                line = None
                if self.error:
                    self.error = False
                    LOG.info("Dialogue log writing resumed")
            except (OSError, ValueError) as exc:
                if not self.error:
                    LOG.warning("Dialogue log unavailable (%s, errno=%s); retrying",
                                type(exc).__name__, getattr(exc, "errno", None))
                self.error = True
                rescan = 0
                if self.closing.wait(1):
                    LOG.error("Dialogue log shutdown during disk error; pending record=%s, queued=%d",
                              line is not None, self.queue.qsize())
                    break
        if stream:
            try:
                stream.close()
            except OSError as exc:
                self.error = True
                LOG.error("Dialogue log close failed (errno=%s)", exc.errno)

    async def close(self):
        self.closing.set()
        try:
            self.queue.put_nowait(None)
        except Full:
            pass
        await asyncio.to_thread(self.thread.join, 3)
        if self.thread.is_alive() or self.lost:
            LOG.error("Dialogue log shutdown: %d lost, %d queued", self.lost, self.queue.qsize())
