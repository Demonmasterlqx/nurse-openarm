"""Profiles: prompt, voice, greeting, tool whitelist and motion speed."""

from dataclasses import dataclass
from pathlib import Path

import tomllib


@dataclass(frozen=True)
class Profile:
    name: str
    instructions: str  # Markdown body after the TOML block
    tools: list[str]
    speed_scale: float  # (0, 1]
    voice: str
    greeting: str


def load_profile(directory: Path, name: str) -> Profile:
    """Read `<directory>/<name>/profile.md`.

    Format: a TOML block between two `+++` lines, then the Markdown body.
    TOML keys: schema_version = 1 (required), tools (required list),
    speed_scale (required, 0 < s <= 1), voice (default ""), greeting (default "").
    Raise ValueError on a missing key, an unknown key, an empty body or an
    out-of-range speed_scale. Parse with tomllib.
    """
    lines = (directory / name / "profile.md").read_text(encoding="utf-8").splitlines()
    if not lines or lines[0] != "+++" or "+++" not in lines[1:]:
        raise ValueError("expected TOML between +++ lines")
    end = lines.index("+++", 1)
    data = tomllib.loads("\n".join(lines[1:end]))
    required = {"schema_version", "tools", "speed_scale"}
    missing = required - data.keys()
    unknown = data.keys() - required - {"voice", "greeting"}
    if missing or unknown:
        raise ValueError(f"profile keys: missing {sorted(missing)}, unknown {sorted(unknown)}")
    version = data.pop("schema_version")
    if type(version) is not int or version != 1:
        raise ValueError("schema_version must be 1")
    tools = data["tools"]
    if not isinstance(tools, list) or not all(isinstance(n, str) for n in tools):
        raise ValueError("tools must be a list of names")
    speed = data["speed_scale"]
    if type(speed) not in (int, float) or not 0 < speed <= 1:
        raise ValueError("speed_scale must be in (0, 1]")
    data["speed_scale"] = float(speed)
    for key in ("voice", "greeting"):
        if not isinstance(data.setdefault(key, ""), str):
            raise ValueError(f"{key} must be a string")
    body = "\n".join(lines[end + 1 :]).strip()
    if not body:
        raise ValueError("empty profile instructions")
    return Profile(name=name, instructions=body, **data)
