"""Build verified simulation dependencies as a reusable ROS underlay."""

import hashlib
import json
import os
import shutil
import subprocess
from pathlib import Path

from athena_ros2.workspace import (
    PX4_MSGS_SOURCE,
    VICON_BRIDGE_SOURCES,
    cache_dir,
    git,
    git_root,
    groundstation_pins,
)

BUILD_VARIABLES = {
    "PATH", "ROS_DISTRO", "PYTHONPATH", "LD_LIBRARY_PATH", "PKG_CONFIG_PATH",
    "CC", "CXX", "CPPFLAGS", "CFLAGS", "CXXFLAGS", "LDFLAGS", "MAKEFLAGS",
    "CPATH", "CPLUS_INCLUDE_PATH", "C_INCLUDE_PATH", "LIBRARY_PATH",
}


def pinned_dependencies(workspace: Path, discovered: list, aaa: bool, application: str) -> dict | None:
    """Only split out the canonical, clean platform dependencies."""

    sources = VICON_BRIDGE_SOURCES if aaa else (PX4_MSGS_SOURCE,)
    if application in {source.name for source in sources}:
        return None
    packages = {package.findtext("name"): manifest.parent for manifest, package in discovered}
    if any(packages.get(source.name) != workspace / source for source in sources):
        return None
    platform = Path(os.environ.get("ATHENA_PLATFORM_ROOT", "/opt/drone_platform"))
    try:
        pins = groundstation_pins(platform, sources)
        for source, pin in pins.items():
            checkout = workspace / source
            if (git_root(checkout) != checkout or git(checkout, "rev-parse", "HEAD") != pin.sha
                    or git(checkout, "status", "--porcelain", "--untracked-files=all")):
                return None
    except (OSError, ValueError, subprocess.SubprocessError):
        return None
    return pins


def build_underlay(workspace: Path, run_dir: Path, discovered: list, environment: dict[str, str],
                   image: str, *, aaa: bool, application: str) -> dict | None:
    if not (pins := pinned_dependencies(workspace, discovered, aaa, application)):
        return None
    # The checkout revision, image, and compiler settings must match to reuse compiled ROS interfaces.
    build_env = {name: value for name, value in environment.items()
                 if name in BUILD_VARIABLES or name.startswith(("AMENT_", "CMAKE_", "COLCON_"))}
    identity = {"image": image, "environment": build_env,
                "sources": {str(source): [pin.url, pin.sha] for source, pin in pins.items()}}
    key = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()
    root = cache_dir(workspace, "simulation_dependencies") / key
    root.mkdir(exist_ok=True)
    install = root / "install"
    complete = root / "complete"
    packages = [source.name for source in pins]
    log = run_dir / "dependency_build.log"

    def installed():
        return (install / "local_setup.bash").is_file() and all(
            (install / package / "share" / package / "package.xml").is_file() for package in packages
        )

    reused = complete.is_file() and installed()
    if reused:
        log.write_text(f"Reused pinned ROS dependencies in {install}.\n", encoding="utf-8")
    else:
        complete.unlink(missing_ok=True)
        shutil.rmtree(root / "build", ignore_errors=True)
        shutil.rmtree(install, ignore_errors=True)
        with log.open("w", encoding="utf-8") as output:
            built = subprocess.run([
                "colcon", "--log-base", str(root / "log"), "build",
                "--base-paths", *(str(workspace / source) for source in pins),
                "--build-base", str(root / "build"), "--install-base", str(install),
            ], cwd=workspace, env=environment, stdout=output, stderr=subprocess.STDOUT, timeout=600, check=False)
        if built.returncode or not installed() or pinned_dependencies(workspace, discovered, aaa, application) != pins:
            return None
        complete.touch()
    return {"install": str(install), "packages": packages, "reused": reused}
