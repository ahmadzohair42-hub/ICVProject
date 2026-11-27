"""Configuration loader resolving YAML files from local workspace or ROS 2 share."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, Optional
import yaml


def find_project_root() -> Path:
    """Return the ICVProject root directory if running from the source tree."""
    current = Path(__file__).resolve()
    for parent in current.parents:
        if (parent / "config").is_dir() and (parent / "package.xml").is_file():
            return parent
    return current.parents[2]


def resolve_config_path(filename: str, explicit_path: Optional[str] = None) -> Path:
    """Resolve a configuration file path across explicit, source tree, and ROS share."""
    if explicit_path:
        path = Path(explicit_path).expanduser().resolve()
        if path.is_file():
            return path
        raise FileNotFoundError(f"Explicit config file not found: {path}")

    local_candidate = find_project_root() / "config" / filename
    if local_candidate.is_file():
        return local_candidate

    try:
        from ament_index_python.packages import get_package_share_directory

        share_candidate = Path(get_package_share_directory("icv_teleop")) / "config" / filename
        if share_candidate.is_file():
            return share_candidate
    except Exception:
        pass

    raise FileNotFoundError(f"Configuration file '{filename}' could not be located.")


def load_yaml_config(filename: str, explicit_path: Optional[str] = None) -> Dict[str, Any]:
    """Load a YAML configuration file into a dictionary."""
    path = resolve_config_path(filename, explicit_path)
    with path.open("r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    if not isinstance(data, dict):
        raise ValueError(f"Expected mapping in config file {path}, got {type(data).__name__}")
    return data


def save_yaml_config(path: Path, data: Dict[str, Any]) -> None:
    """Persist a dictionary cleanly to a YAML file."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        yaml.safe_dump(data, handle, sort_keys=False, default_flow_style=False)
