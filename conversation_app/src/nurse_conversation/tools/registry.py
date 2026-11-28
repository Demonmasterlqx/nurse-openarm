"""Discovers Tool subclasses and filters them by profile."""

from importlib import import_module
from inspect import getmembers, isclass
from pkgutil import iter_modules

from jsonschema import ValidationError, validate

from . import __path__
from .core import Tool, ToolContext


class ToolRegistry:
    def __init__(self, enabled: list[str]) -> None:
        """Import every module in this package, instantiate each Tool subclass.

        Fail on duplicate names, on a module whose file name differs from its
        Tool.name, and on any name in `enabled` that has no tool. Keep only the
        tools listed in `enabled`, in that order.
        """
        available = {}
        for module in iter_modules(__path__):
            source = import_module(f"{__package__}.{module.name}")
            for _, cls in getmembers(source, isclass):
                if cls is Tool or cls.__module__ != source.__name__ or not issubclass(cls, Tool):
                    continue
                if cls.name in available:
                    raise ValueError(f"duplicate tool {cls.name}")
                if cls.name != module.name:
                    raise ValueError(f"tool {cls.name} in module {module.name}")
                available[cls.name] = cls()
        unknown = set(enabled) - available.keys()
        if unknown:
            raise ValueError(f"unknown tools {sorted(unknown)}")
        if len(set(enabled)) != len(enabled):
            raise ValueError("duplicate names in tool whitelist")
        self.tools = {name: available[name] for name in enabled}

    def schemas(self) -> list[dict]:
        return [tool.schema() for tool in self.tools.values()]

    def names(self) -> list[str]:
        return list(self.tools)

    async def call(self, ctx: ToolContext, name: str, arguments: dict) -> dict:
        """Run one model tool call.

        Model output is external input: an unknown or disabled name, or
        arguments that do not match parameters_schema, return
        {"error": "..."} to the model instead of raising. Validate with
        `jsonschema`. Exceptions raised inside a tool propagate.
        """
        if name not in self.tools:
            return {"error": f"unknown or disabled tool: {name}"}
        tool = self.tools[name]
        try:
            validate(arguments, tool.parameters_schema)
        except ValidationError as exc:
            return {"error": exc.message}
        return await tool(ctx, **arguments)
