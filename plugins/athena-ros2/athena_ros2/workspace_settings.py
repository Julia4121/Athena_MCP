"""Read optional workspace defaults from athena.toml."""

import os
import tomllib
from pathlib import Path

from athena_ros2 import defaults

PATH_KEYS = {"platform_root", "atlas_root"}
SIMULATION_KEYS = {"drone_model", "headed", "background", "timeout_seconds"}


def _check_keys(settings: dict, allowed: set[str], location: str) -> None:
    if unknown := settings.keys() - allowed:
        raise ValueError(f"Unknown setting in {location}: {', '.join(sorted(unknown))}")


def read_settings(workspace: Path | None) -> dict:
    if workspace is None:
        return {}
    path = workspace / "athena.toml"
    try:
        with path.open("rb") as file:
            settings = tomllib.load(file)
    except FileNotFoundError:
        return {}
    except (OSError, ValueError) as exc:
        raise ValueError(f"Could not read {path}: {exc}") from exc

    _check_keys(settings, {"github_owner", "paths", "simulation"}, str(path))
    for name, allowed in (("paths", PATH_KEYS), ("simulation", SIMULATION_KEYS)):
        section = settings.get(name, {})
        if not isinstance(section, dict):
            raise ValueError(f"{name} in {path} must be a TOML table")
        _check_keys(section, allowed, f"[{name}] in {path}")
    return settings


def checkout_paths(workspace: Path | None, **fallbacks: str) -> dict[str, Path]:
    overrides = {key: os.environ.get(f"ATHENA_{key.upper()}") for key in fallbacks}
    paths = read_settings(workspace).get("paths", {}) if None in overrides.values() else {}
    resolved = {}
    for key, fallback in fallbacks.items():
        override = overrides[key]
        if override is None and key in paths:
            value = paths[key]
            if not isinstance(value, str) or not value.strip():
                raise ValueError(f"paths.{key} in {workspace / 'athena.toml'} must be a non-empty path string")
            path = workspace / Path(value).expanduser()
        else:
            path = Path(fallback if override is None else override).expanduser()
        resolved[key] = path.resolve()
    return resolved


def simulation_options(workspace: Path, arguments: dict) -> dict:
    configured = read_settings(workspace).get("simulation", {})
    built_in = {
        "drone_model": defaults.SIMULATION_DRONE_MODEL,
        "headed": defaults.SIMULATION_HEADED,
        "background": defaults.SIMULATION_BACKGROUND,
        "timeout_seconds": defaults.SIMULATION_TEST_TIMEOUT_SECONDS,
    }
    options = {}
    for key, fallback in built_in.items():
        if arguments.get(key) is not None:
            options[key] = arguments[key]
            continue
        env_var = f"ATHENA_SIMULATION_{key.upper()}"
        override = os.environ.get(env_var)
        if override is None:
            value = configured.get(key, fallback)
            location = f"simulation.{key} in {workspace / 'athena.toml'}"
        else:
            value = override.strip().lower()
            location = env_var
            if key in {"headed", "background"}:
                value = {"true": True, "false": False, "1": True, "0": False}.get(value)
            if key == "timeout_seconds":
                try:
                    value = int(value)
                except ValueError as exc:
                    raise ValueError(f"{location} must be an integer") from exc

        if key == "drone_model" and value not in ("x500", "dev_drone"):
            raise ValueError(f'{location} must be "x500" or "dev_drone"')
        if key in {"headed", "background"} and type(value) is not bool:
            raise ValueError(f"{location} must be true or false")
        if key == "timeout_seconds" and (
            type(value) is not int or not 1 <= value <= defaults.SIMULATION_MAX_TEST_TIMEOUT_SECONDS
        ):
            raise ValueError(f"{location} must be an integer from 1 to {defaults.SIMULATION_MAX_TEST_TIMEOUT_SECONDS}")
        options[key] = value
    return options
