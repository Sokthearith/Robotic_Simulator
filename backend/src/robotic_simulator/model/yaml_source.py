"""Read YAML and remember the line of every value, for error messages.

PyYAML's composer gives a node tree with positions. We build plain Python
data from it ourselves, so we can also record ``path -> line`` and reject
duplicate keys (which ``yaml.safe_load`` silently overwrites).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import yaml

Path = tuple[str | int, ...]


class YamlSyntaxError(Exception):
    def __init__(self, line: int, message: str) -> None:
        super().__init__(message)
        self.line = line
        self.message = message


@dataclass
class YamlDocument:
    data: Any
    lines: dict[Path, int] = field(default_factory=dict)

    def line_of(self, path: Path) -> int:
        """Line of the deepest existing value on ``path`` (1-based)."""
        for end in range(len(path), -1, -1):
            line = self.lines.get(tuple(path[:end]))
            if line is not None:
                return line
        return 1


def parse_yaml(text: str) -> YamlDocument:
    try:
        node = yaml.compose(text, Loader=yaml.SafeLoader)
    except yaml.MarkedYAMLError as exc:
        mark = exc.problem_mark or exc.context_mark
        line = mark.line + 1 if mark else 1
        raise YamlSyntaxError(line, f"YAML syntax error: {exc.problem or exc}") from exc
    doc = YamlDocument(data=None)
    if node is None:
        return doc
    constructor = yaml.SafeLoader("")  # only used to resolve scalar values

    def build(n: yaml.Node, path: Path) -> Any:
        doc.lines[path] = n.start_mark.line + 1
        if isinstance(n, yaml.MappingNode):
            constructor.flatten_mapping(n)  # resolve YAML merge keys (<<)
            out: dict[Any, Any] = {}
            for key_node, value_node in n.value:
                key = constructor.construct_object(key_node, deep=True)
                if not isinstance(key, str):
                    key = str(key)
                if key in out:
                    raise YamlSyntaxError(
                        key_node.start_mark.line + 1, f"duplicate key {key!r} in the same block"
                    )
                out[key] = build(value_node, (*path, key))
                doc.lines[(*path, key)] = key_node.start_mark.line + 1
            return out
        if isinstance(n, yaml.SequenceNode):
            return [build(item, (*path, i)) for i, item in enumerate(n.value)]
        return constructor.construct_object(n, deep=True)

    doc.data = build(node, ())
    return doc
