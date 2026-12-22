"""Materialize exact Git trees, including the three Robonix IDL submodules.

A local mirror supplied via --sources is read exclusively with git archive.
Patch only managed build copies. No updates to the caller's other checkouts.
"""

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

import yaml
from paths import home

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SOURCES = json.loads((HERE / "sources.json").read_text())
PACKAGES = ("go2_sensors", "go2_chassis", "go2_description")


def current_manifest(package):
    """Bridge the Go2 and scan-converter package descriptors to Robonix 1.2."""
    path = package / "package_manifest.yaml"
    data = yaml.safe_load(path.read_text())
    for cap in data["capabilities"]:
        if cap["name"].endswith("/driver"):
            cap.update(name="robonix/lifecycle/driver", transport="grpc")
        else:
            cap["transport"] = "ros2"
        if package.name == "service-pcld2lscan-rbnx" and cap["name"].endswith("/scan"):
            cap["path"] = "capabilities/scan.v1.toml"
            if not (package / cap["path"]).is_file():
                raise FileNotFoundError(package / cap["path"])
    (package / "package_manifest.indoor.yaml").write_text(yaml.safe_dump(data, sort_keys=False))


def native_manifest(package):
    """Keep the registered service ID and use the upstream host-ROS commands."""
    native = yaml.safe_load((package / "package_manifest.jetson-native.yaml").read_text())
    catalog = yaml.safe_load((package / "package_manifest.yaml").read_text())
    # The native variants still carry earlier display names. Take the public
    # package metadata from the same revision, preserving the deployment IDs.
    native["package"] = catalog["package"]
    for cap in native["capabilities"]:
        if cap["name"].endswith("/driver"):
            cap.update(name="robonix/lifecycle/driver", transport="grpc")
    if package.name == "service-navigation-rbnx":
        native["capabilities"].append(
            dict(name="robonix/service/navigation/navigate/through", transport="grpc")
        )
    if package.name == "service-map-rbnx":
        # These contracts are registered on both transports by atlas_bridge.
        registered = {c["name"] for c in native["capabilities"]}
        for method in ("get_pose", "get_mode", "reset_map", "delete_map"):
            name = "robonix/service/map/" + method
            if name not in registered:
                native["capabilities"].append(dict(name=name, transport=["mcp", "grpc"]))
    (package / "package_manifest.indoor.yaml").write_text(yaml.safe_dump(native, sort_keys=False))


def export_tree(path, destination, mirror):
    spec = SOURCES[path]
    sha = spec["commit"]
    print(f"  {spec['repo']} @ {sha[:12]}", flush=True)
    destination.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as tmp:
        tmp = Path(tmp)
        if mirror is not None:
            source = mirror / path
            if not (source / ".git").exists() and (mirror / Path(path).name).exists():
                source = mirror / Path(path).name
            if not source.is_dir():
                raise FileNotFoundError(f"Missing local source {source} at {sha}")
        else:
            source = tmp / "fetch"
            subprocess.run(["git", "init", "--quiet", "--bare", source], check=True)
            subprocess.run(
                [
                    "git",
                    "-C",
                    source,
                    "fetch",
                    "--no-tags",
                    "--depth=1",
                    f"https://github.com/{spec['repo']}.git",
                    sha,
                ],
                check=True,
            )
        resolved = subprocess.check_output(
            ["git", "-C", source, "rev-parse", "--verify", sha + "^{commit}"], text=True
        ).strip()
        if resolved != sha:
            raise RuntimeError(f"Unexpected revision for {path}: {resolved}")
        archive = tmp / "src.tar"
        subprocess.run(["git", "-C", source, "archive", "--output", archive, sha], check=True)
        subprocess.run(["tar", "-xf", archive, "-C", destination], check=True)
    patch = HERE / "patches" / (path + ".patch")
    if patch.exists():
        subprocess.run(
            ["git", "apply", "--no-index", "--whitespace=error", patch], cwd=destination, check=True
        )


def robot_files():
    raw = subprocess.check_output(
        [
            "git",
            "-C",
            ROOT,
            "ls-files",
            "-z",
            "--",
            *("packages/" + p for p in PACKAGES),
            # The existing guarded chassis build runs these checks from its repository root.
            "robonix_manifest.yaml",
            "scripts/staged_nav2_goal_dispatch.py",
            "scripts/validate_staged_nav2_result.py",
        ]
    )
    return [Path(os.fsdecode(rel)) for rel in raw.split(b"\0") if rel]


def stage(mirror, client=False):
    dest = home() / "services"
    dest.mkdir(parents=True, exist_ok=True, mode=0o700)
    for name in [k for k in SOURCES if "/" not in k] + ["robot-unitree-go2"]:
        if SOURCES.get(name, {}).get("optional") == "client" and not client:
            continue
        robot = name == "robot-unitree-go2"
        key = hashlib.sha256(b"go2-indoor-source-v1")
        if not robot:
            related = {k: v for k, v in SOURCES.items() if k == name or k.startswith(name + "/")}
            key.update(json.dumps(related, sort_keys=True).encode())
            patch = HERE / "patches" / (name + ".patch")
            if patch.exists():
                key.update(patch.read_bytes())
        if robot or name.startswith("service-"):
            key.update(Path(__file__).read_bytes())
        if robot:
            files = robot_files()
            for rel in files:
                key.update(str(rel).encode())
                key.update((ROOT / rel).read_bytes())
                key.update(bytes([os.access(ROOT / rel, os.X_OK)]))
        out = dest / name
        stamp = out / ".go2-source"
        if stamp.is_file() and stamp.read_text() == key.hexdigest():
            print("  cached", name)
            continue
        if out.exists() and not stamp.is_file():
            raise RuntimeError(f"Unmanaged directory {out}. Select another GO2_INDOOR_HOME.")
        with tempfile.TemporaryDirectory(dir=dest) as tmp:
            tree = Path(tmp) / name
            if robot:
                for rel in files:
                    (tree / rel).parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(ROOT / rel, tree / rel)
                for package in PACKAGES:
                    current_manifest(tree / "packages" / package)
            else:
                export_tree(name, tree, mirror)
                for prefix in SOURCES:
                    if prefix.startswith(name + "/"):
                        export_tree(prefix, Path(tmp) / prefix, mirror)
                if name == "service-pcld2lscan-rbnx":
                    current_manifest(tree)
                if name in ("service-map-rbnx", "service-navigation-rbnx"):
                    native_manifest(tree)
            (tree / ".go2-source").write_text(key.hexdigest())
            if out.exists():
                previous = Path(tempfile.mkdtemp(prefix="previous-", dir=dest))
                print("  preserving previous build in", previous)
                out.rename(previous / name)
            tree.rename(out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--sources", type=Path, help="Parent of local Git mirrors (no downloads for these sources)"
    )
    parser.add_argument("--client", action="store_true")
    args = parser.parse_args()
    os.umask(0o077)
    stage(args.sources, args.client)
