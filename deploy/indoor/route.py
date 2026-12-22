"""Record map-frame waypoints, preview any ordered list, or run it under supervision."""

import argparse
import fcntl
import json
import math
import os
import signal
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, contextmanager
from threading import Event, Thread
from urllib.request import ProxyHandler, build_opener

from paths import home, map_id
from preview import write_preview
from staged_nav import EndSession, Trial


def state():
    # Local state must not pass through a configured HTTP proxy.
    with build_opener(ProxyHandler({})).open(
        "http://127.0.0.1:8091/api/state", timeout=2.5
    ) as response:
        return json.load(response)


def checked(values):
    if len(values) != 3 or not all(
        isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in values
    ):
        raise ValueError("Expected finite map X Y YAW (metres, radians)")
    return tuple(map(float, values))


def same_map(live, mid):
    grid = live.get("navigation_grid") or {}
    if (
        live.get("map_id") != mid
        or live.get("mode") != "localization"
        or not live.get("has_map")
        or (live.get("localization") or {}).get("phase") != "ready"
        or live.get("generation") is None
        or grid.get("error")
        or grid.get("map_id", mid) != mid
        or (live.get("checkpoint_restore") or {}).get("preview")
    ):
        raise RuntimeError("Check the selected saved map and localization in http://127.0.0.1:8091")
    return live["generation"]


def waypoint_file(mid):
    return home() / "state/waypoints" / (map_id(mid) + ".jsonl")


def waypoints(mid):
    path = waypoint_file(mid)
    result = {}
    if path.exists():
        with path.open(encoding="utf-8") as stream:
            fcntl.flock(stream, fcntl.LOCK_SH)
            for line in stream:
                row = json.loads(line)
                if row["map_id"] == mid:
                    result[row["name"]] = checked(row["pose"])
    return result


def mark(mid, label, vals):
    path = waypoint_file(mid)
    if not label.strip() or label.startswith("-"):
        raise ValueError("Use a non-empty waypoint name without a leading hyphen")
    data = state()
    generation = same_map(data, mid)
    pose = data.get("pose") or {}
    goal = checked(vals or [pose.get(k) for k in ("x", "y", "theta")])
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    row = dict(
        name=label,
        pose=goal,
        map_id=mid,
        generation=generation,
        unix_time=time.time(),
        source="provided" if vals else "localized",
    )
    line = json.dumps(row, ensure_ascii=False)
    with path.open("a", encoding="utf-8") as stream:
        fcntl.flock(stream, fcntl.LOCK_EX)
        stream.write(line + "\n")
    print(line)


def targets_for(mid, names):
    saved = waypoints(mid)
    unknown = [name for name in names if name not in saved]
    if unknown:
        raise ValueError(
            f"Unknown stops for {mid}: {', '.join(unknown)}. Use mark first. Saved: {', '.join(saved)}"
        )
    return [(name, saved[name]) for name in names]


@contextmanager
def route_lock():
    home().mkdir(parents=True, exist_ok=True, mode=0o700)
    with (home() / "route.lock").open("a") as stream:
        try:
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError("Another indoor route is already running") from exc
        yield


def checked_leg(t, stack, validate):
    """Check localization throughout the active leg without blocking stop or ROS callbacks."""
    done = Event()
    faults = []

    def follow():
        while not done.wait(0.45):
            try:
                validate()
            except Exception as exc:
                faults.append(exc)
                return

    def check():
        if faults:
            raise RuntimeError("Navigation map unavailable: " + str(faults[0])) from faults[0]

    observer = Thread(target=follow, name="navigation-map-observer", daemon=True)
    t.route_health = check
    observer.start()
    try:
        t.go(t.number, stack)
        t.tick()
        check()
        if t.planned is not None or t.run_id:
            raise RuntimeError("Unconfirmed navigation result")
    finally:
        done.set()
        t.route_health = None


def route(t, stack, mid, targets, execute, fetch=state):
    targets = [(label, checked(pose)) for label, pose in targets]
    if not targets:
        raise ValueError("Select waypoints first")
    initial = fetch()
    generation = same_map(initial, mid)
    revision = (initial.get("navigation_grid") or {}).get("revision")

    def validate():
        data = fetch()
        if (
            same_map(data, mid) != generation
            or (data.get("navigation_grid") or {}).get("revision") != revision
        ):
            raise RuntimeError("Map changed during this route")
        return data

    # Between goals the adapter may remain armed. Keep stop responsive even if
    # the local map service is slow. Never wait for HTTP during disarm.
    pool = ThreadPoolExecutor(max_workers=1)

    def current():
        result = pool.submit(validate)
        while not result.done():
            t.tick()
        t.tick()
        return result.result()

    previous = None
    try:
        for label, goal in targets:
            current()
            t.log(
                "waypoint",
                name=label,
                map_id=mid,
                generation=generation,
                revision=revision,
                goal=goal,
            )
            t.plan(goal, start=None if execute else previous)
            current()
            if t.planned is None:
                raise RuntimeError("No path to " + label)
            if execute:
                checked_leg(t, stack, validate)
                observed = current()
                t.log("arrived", name=label, pose=observed.get("pose"))
            previous = goal
        t.log(
            "route_complete" if execute else "preview_complete", waypoints=[x[0] for x in targets]
        )
    finally:
        pool.shutdown(wait=False, cancel_futures=True)


def run(args, targets):
    import rclpy
    from rclpy.signals import SignalHandlerOptions

    args.plan_only = not args.execute
    logs = home() / "routes"
    logs.mkdir(parents=True, exist_ok=True, mode=0o700)
    path = tempfile.mkdtemp(dir=logs, prefix=time.strftime("%Y%m%d-%H%M%S-"))
    print("Route log:", path, flush=True)
    with (
        open(os.path.join(path, "events.jsonl"), "x", encoding="utf-8") as stream,
        ExitStack() as stack,
    ):
        if args.execute:
            stack.enter_context(route_lock())
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("go2_station_route")
        stack.callback(node.destroy_node)
        t = Trial(node, args, stream)
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            prev = signal.signal(sig, lambda n, _: t.interrupt("signal " + str(n)))
            stack.callback(signal.signal, sig, prev)
        if args.execute:
            t.stdin_fd = sys.stdin.fileno()
            print("Supervised route. Type stop + Enter or press Ctrl+C to stop.", flush=True)
        try:
            end = time.monotonic() + 12
            while not t.planner.server_is_ready() or (
                args.execute
                and (not t.chassis.status or not t.chassis.arm_client.service_is_ready())
            ):
                if time.monotonic() >= end:
                    raise TimeoutError("Waiting for Nav2 or the supervised chassis")
                t.tick()
            route(t, stack, args.map, targets, args.execute)
            if not args.execute:
                try:
                    write_preview(stream.name, state)
                except (OSError, ValueError, KeyError) as exc:
                    print(
                        f"Preview image unavailable: {exc}. The paths are in {stream.name}.",
                        file=sys.stderr,
                    )
        except EndSession as exc:
            t.log("operator_stop", reason=str(exc))
            return 130
        except Exception as exc:
            t.log("error", reason=str(exc))
            raise
        finally:
            errors = t.cleanup()
            if errors:
                raise RuntimeError(" / ".join(errors))
    return 0


def main(argv=None):
    os.umask(0o077)
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status", help="Show map, localization and pose")
    mark_cmd = sub.add_parser("mark", help="Record the stationary pose, or supply X Y YAW")
    mark_cmd.add_argument("map", type=map_id)
    mark_cmd.add_argument("label")
    mark_cmd.add_argument("pose", nargs="*", type=float)
    sub.add_parser("list", help="List saved waypoints offline").add_argument("map", type=map_id)
    plan = sub.add_parser("plan", help="Preview a route without arming")
    plan.add_argument("map", type=map_id)
    plan.add_argument("names", nargs="+")
    plan.add_argument(
        "--execute",
        action="store_true",
        help="Request motion on the attended, supervised deployment",
    )
    plan.add_argument("--leg-timeout", type=float, default=360, help="Timeout per goal in seconds")
    args = parser.parse_args(argv)
    try:
        if args.cmd == "status":
            data = state()
            result = {k: data.get(k) for k in ("mode", "map_id", "has_map", "generation", "pose")}
            result["localization"] = (data.get("localization") or {}).get("phase")
            session = data.get("mapping_session") or {}
            result["mapped_m2"] = session.get("known_area_m2")
            result["checkpoint"] = (session.get("last_checkpoint") or {}).get("checkpoint_id")
            print(json.dumps(result, ensure_ascii=False, indent=2))
            return 0
        if args.cmd == "mark":
            return mark(args.map, args.label, args.pose)
        if args.cmd == "list":
            print(json.dumps(waypoints(args.map), ensure_ascii=False, indent=2))
            return 0
        if not 0 < args.leg_timeout < math.inf:
            parser.error("Use a positive finite leg timeout")
        return run(args, targets_for(args.map, args.names))
    except Exception as exc:
        print(f"Route stopped: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
