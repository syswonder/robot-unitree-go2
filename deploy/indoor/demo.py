"""Exercise native SLAM, localization and the route loop inside demo.sh's private ROS graph."""

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from contextlib import ExitStack, contextmanager
from pathlib import Path
from types import SimpleNamespace
from urllib.request import ProxyHandler, Request, build_opener

import yaml
from paths import home
from preview import write_preview
from profile_go2 import render
from room import require_isolation
from route import mark, route, same_map, state, targets_for
from staged_nav import Trial

MAP = "demo_room"
STOPS = {"入口": (1.3, 0.0, 0.0), "转角": (3.3, 0.0, math.pi / 2), "房间": (3.3, 2.25, math.pi / 2)}


class SimulatedActuator:
    """State in memory only. The actual chassis provider remains passive throughout."""

    status = "DISARMED: simulation"

    def set_arm(self, enabled, tick):
        self.status = ("ARMED" if enabled else "DISARMED") + ": simulation"
        return "simulation only"

    def check(self, expected):
        if self.status != expected + ": simulation":
            raise RuntimeError(self.status)


def wait_for(function, processes, timeout=100):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        for p in processes:
            if p.poll() is not None:
                raise RuntimeError(f"{p.args} exited. See {Path.cwd()}")
        try:
            if value := function():
                return value
        except OSError:
            pass
        time.sleep(0.2)
    raise TimeoutError(f"No response in {timeout}s. See {Path.cwd()}")


def post(endpoint, payload):
    req = Request(
        "http://127.0.0.1:8091/api/" + endpoint,
        json.dumps(payload).encode(),
        {"Content-Type": "application/json"},
    )
    with build_opener(ProxyHandler({})).open(req, timeout=65) as response:
        reply = json.load(response)
    if not reply.get("ok"):
        raise RuntimeError(reply)
    return reply


def stop(child):
    if child.poll() is None:
        os.killpg(child.pid, signal.SIGINT)
        try:
            child.wait(12)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGTERM)
            child.wait(5)


@contextmanager
def stack_for(kind, mid="", session=None):
    folder = home() / (session or kind)
    folder.mkdir(mode=0o700)
    os.chdir(folder)
    if mid == "demo_updated":
        Path("cabinet").touch()
    cfg = render(folder, kind, "lo", mid)
    cfg["primitive"] = [p for p in cfg["primitive"] if p["name"] != "go2_sensors"]
    if any(p.get("config", {}).get("allow_motion") for p in cfg["primitive"]):
        raise RuntimeError("Simulation requires a passive deployment")
    os.environ.update(cfg["env"])
    Path("robonix_manifest.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False))
    with ExitStack() as stack:

        def run(name, cmd):
            log = stack.enter_context(open(name + ".log", "w"))
            child = subprocess.Popen(
                cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
            )
            stack.callback(stop, child)
            return child

        subprocess.run(["rbnx", "update", "-y"], check=True)
        feed = run("sensors", [sys.executable, str(Path(__file__).with_name("room.py").resolve())])
        boot = run("boot", ["rbnx", "boot", "--no-update-check", "-v"])
        try:
            wait_for(lambda: state().get("has_map"), [boot, feed])
            yield [boot, feed]
        finally:
            if boot.poll() is None:
                with open("shutdown.log", "w") as log:
                    subprocess.run(
                        ["rbnx", "shutdown"],
                        stdout=log,
                        stderr=subprocess.STDOUT,
                        timeout=90,
                        check=True,
                    )


def navigate(children, mid):
    import rclpy
    from rclpy.signals import SignalHandlerOptions

    def localized():
        live = state()
        return live if (live.get("localization") or {}).get("phase") == "ready" else None

    live = wait_for(localized, children)
    same_map(live, mid)
    for name, goal in STOPS.items():
        mark(mid, name, goal)
    targets = targets_for(mid, list(STOPS))
    with ExitStack() as stack:
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("go2_indoor_demo")
        stack.callback(node.destroy_node)
        trial = Trial(
            node,
            SimpleNamespace(plan_only=True, leg_timeout=95),
            stack.enter_context(open("events.jsonl", "x")),
        )
        wait_for(lambda: (trial.tick() or trial.planner.server_is_ready()), children)
        print("3/4 · Preview with the Nav2 planner")
        route(trial, stack, mid, targets, False)
        write_preview(trial.stream.name, state)
        print("4/4 · Navigate in simulation")
        trial.chassis = SimulatedActuator()
        try:
            route(trial, stack, mid, targets, True)
        finally:
            errors = trial.cleanup()
            if errors:
                raise RuntimeError(" / ".join(errors))


def survey(children):
    Path("survey").touch()
    wait_for(Path("surveyed").exists, children, 45)


def wait_for_mapping(children):
    def active():
        live = state()
        return (
            live["mode"] == "mapping"
            and live.get("pose")
            and (live.get("mapping_session") or {}).get("state") == "mapping"
        )

    wait_for(active, children)


def rollback(children):
    """Use the real WebUI API and its automatic policy. Only for the isolated synthetic room."""

    def checkpoint():
        return state()["mapping_session"].get("last_checkpoint") or {}

    print("Checkpoint · wait for automatic save, then create a newer checkpoint")
    saved = wait_for(checkpoint, children)
    post("checkpoints/create", {})
    wait_for(
        lambda: checkpoint().get("checkpoint_id") not in (None, saved["checkpoint_id"]), children
    )
    print("Checkpoint · restore the earlier automatic save", saved["checkpoint_id"])
    post("checkpoints/restore", {k: saved[k] for k in ("session_id", "checkpoint_id")})
    selection = state()["checkpoint_restore"]
    if not selection["preview"] or selection["state"] != "waiting_for_position":
        raise RuntimeError("Expected checkpoint placement preview")
    # The synthetic sensor is still at its surveyed corner.
    post("checkpoints/restore/confirm", dict(token=selection["token"], position_confirmed=True))
    wait_for_mapping(children)


def extend_and_rebuild():
    print("Continuation · restart at the entrance, then survey beyond the original corner")
    with stack_for("continue", MAP) as children:
        wait_for_mapping(children)
        survey(children)
        print(post("save", {"map_id": "demo_extended"}))

    print("Local rebuild · select a polygon, localize outside it and survey the new cabinet")
    with stack_for("navigation", "demo_extended", session="rebuild") as children:
        wait_for(lambda: (state().get("localization") or {}).get("phase") == "ready", children)
        # Rebuild the end of the new branch. Leave the only corner connected.
        area = [[1.65, 1.35], [4.1, 1.35], [4.1, 3.1], [1.65, 3.1]]
        prepared = post("mapping/local_update", dict(base_map_id="demo_extended", polygon=area))
        # The simulated sensor starts at (0,0), in retained free space.
        post(
            "mapping/start",
            dict(preparation_id=prepared["preparation_id"], position_confirmed=True),
        )
        wait_for_mapping(children)
        Path("cabinet").touch()
        survey(children)
        saved = post("save", {"map_id": "demo_updated"})
        print(saved)
        result = json.loads(
            (Path(saved["artifact_path"]) / "local-update-finalization.json").read_text()
        )
        if not result["pair_verified"] or not result["new_region_scans"]:
            raise RuntimeError("No verified rescan in the selected region")
        print("Local rebuild · new scans inside the polygon:", result["new_region_scans"])
    return "demo_updated"


def main():
    require_isolation()
    parser = argparse.ArgumentParser()
    parser.add_argument("--full", action="store_true")
    args = parser.parse_args()
    print("1/4 · Map a synthetic room. The real chassis is disabled.")
    with stack_for("mapping") as children:
        survey(children)
        if args.full:
            rollback(children)
        print(post("save", {"map_id": MAP, "note": "Isolated synthetic room"}))
    mid = extend_and_rebuild() if args.full else MAP
    print("2/4 · Restart at the entrance and localize on", mid)
    with stack_for("navigation", mid) as children:
        navigate(children, mid)
    print(f"SIMULATION PASS · {len(STOPS)} destinations · results in {home()}")


if __name__ == "__main__":
    main()
