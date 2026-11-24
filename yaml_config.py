from pathlib import Path

import yaml


def read_yaml(path):
    """Safely load a configuration file and reject duplicate mapping keys."""
    path = Path(path)
    if path.suffix.lower() not in {".yaml", ".yml"}:
        raise ValueError("Expected a .yaml or .yml configuration file")
    text = path.read_text(encoding="utf-8")
    try:
        # safe_load silently keeps the last value of a duplicate key.
        pending = [yaml.compose(text, Loader=yaml.SafeLoader)]
        visited = set()
        while pending:
            node = pending.pop()
            if node in visited:
                continue
            visited.add(node)
            if isinstance(node, yaml.MappingNode):
                keys = set()
                for key, value in node.value:
                    if not isinstance(key, yaml.ScalarNode) or key.tag != "tag:yaml.org,2002:str":
                        raise ValueError(f"Expected a string key at line {key.start_mark.line + 1}")
                    if key.value in keys:
                        raise ValueError(f"Duplicate field {key.value!r} at line {key.start_mark.line + 1}")
                    keys.add(key.value)
                    pending.append(value)
            elif isinstance(node, yaml.SequenceNode):
                pending.extend(node.value)
        return yaml.safe_load(text)
    except yaml.YAMLError as error:
        raise ValueError(str(error)) from error
