"""Long-term facts in one JSON file.  Coupling: filesystem.

Implements ports.MemoryPort.

File format: {"version": 1, "facts": [{"fact_id", "text", "created_at"}]}.
Default path ~/.local/share/nurse_conversation/memory.json (MEMORY_PATH).
Created with its parent directory on first add. Every add/remove rewrites
the file atomically (write to a temp file in the same directory, os.replace).
A file that exists but does not parse, or has another version, raises
ValueError at construction: do not start with a silently empty memory.
At most 100 facts: add() beyond that raises ValueError, which the tool layer
does not catch, so it surfaces as a bug report rather than a silent drop.
fact_id is the first 8 hex digits of a uuid4.
"""

from dataclasses import asdict
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
import time
from uuid import uuid4

from ..ports import MemoryFact


class JsonMemory:
    def __init__(self, path: Path) -> None:
        self.path = path
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            self._facts = []
        else:
            if (
                not isinstance(data, dict)
                or type(data.get("version")) is not int
                or data["version"] != 1
                or not isinstance(data.get("facts"), list)
            ):
                raise ValueError(f"invalid memory format or version: {path}")
            self._facts = []
            for row in data["facts"]:
                match row:
                    case {
                        "fact_id": str(key),
                        "text": str(text),
                        "created_at": (float() | int()) as created,
                    }:
                        self._facts.append(MemoryFact(key, text, created))
                    case _:
                        raise ValueError(f"invalid memory fact in {path}")
            if len(self._facts) > 100:
                raise ValueError("memory is limited to 100 facts")

    def _save(self, facts):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temp = NamedTemporaryFile(mode="w", encoding="utf-8", dir=self.path.parent, delete=False)
        try:
            with temp:
                json.dump(
                    {"version": 1, "facts": [asdict(f) for f in facts]}, temp, ensure_ascii=False
                )
            os.replace(temp.name, self.path)
        finally:
            Path(temp.name).unlink(missing_ok=True)
        self._facts = facts

    def facts(self) -> list[MemoryFact]:
        return list(self._facts)

    def add(self, text: str) -> MemoryFact:
        if len(self._facts) >= 100:
            raise ValueError("memory is limited to 100 facts")
        fact = MemoryFact(uuid4().hex[:8], text, time.time())
        self._save([*self._facts, fact])
        return fact

    def remove(self, fact_id: str) -> bool:
        remaining = [fact for fact in self._facts if fact.fact_id != fact_id]
        if len(remaining) == len(self._facts):
            return False
        self._save(remaining)
        return True


def facts_section(facts: list[MemoryFact]) -> str:
    """Markdown appended to the profile instructions at session start.

    Empty string when there are no facts, otherwise:

        ## 记住的信息

        - [<fact_id>] <text>
        ...
    """
    if not facts:
        return ""
    return "## 记住的信息\n\n" + "\n".join(f"- [{f.fact_id}] {f.text}" for f in facts)
