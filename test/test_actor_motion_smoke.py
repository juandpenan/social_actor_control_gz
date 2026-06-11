#!/usr/bin/env python3
import argparse
import math
import os
import re
import subprocess
import sys
import time


DEFAULT_ACTOR = "demo_guest"
DEFAULT_WORLD = "actor_control_demo"


def run(args, *, env=None, timeout=10):
    return subprocess.run(
        args,
        env=env,
        timeout=timeout,
        check=False,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )


def wait_for(predicate, timeout=12.0, interval=0.25):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(interval)
    return False


def gz_services(env):
    result = run(["gz", "service", "-l"], env=env, timeout=4)
    return result.stdout


def gz_topics(env):
    result = run(["gz", "topic", "-l"], env=env, timeout=4)
    return result.stdout


def request_start(env, control_service, actor):
    payload = f'data: "{{\\"actor_name\\":\\"{actor}\\",\\"command\\":\\"start\\"}}"'
    result = run(
        [
            "gz",
            "service",
            "-s",
            control_service,
            "--reqtype",
            "gz.msgs.StringMsg",
            "--reptype",
            "gz.msgs.StringMsg",
            "--timeout",
            "3000",
            "--req",
            payload,
        ],
        env=env,
        timeout=6,
    )
    decoded = result.stdout.replace('\\"', '"')
    ok = result.returncode == 0 and '"success":true' in decoded
    return ok, result.stdout


def parse_actor_poses(text, actor):
    poses = []
    for block in text.split("pose {"):
        if f'name: "{actor}"' not in block:
            continue

        x = extract_number(block, "x")
        y = extract_number(block, "y")
        z = extract_number(block, "z")
        poses.append((x, y, z))
    return poses


def extract_number(block, field):
    match = re.search(rf"\b{field}:\s*([-+0-9.eE]+)", block)
    return float(match.group(1)) if match else 0.0


def sample_pose(env, pose_topic, actor, seconds=2):
    result = run(
        ["timeout", f"{seconds}s", "gz", "topic", "-e", "-t", pose_topic],
        env=env,
        timeout=seconds + 2,
    )
    poses = parse_actor_poses(result.stdout, actor)
    if not poses:
        raise RuntimeError(f"No {actor} poses received on {pose_topic}.\n{result.stdout}")
    return poses[-1]


def distance_xy(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--world", required=True)
    parser.add_argument("--plugin-path", required=True)
    parser.add_argument("--world-name", default=DEFAULT_WORLD)
    parser.add_argument("--actor", default=DEFAULT_ACTOR)
    parser.add_argument("--sample-delay", default=2.0, type=float)
    parser.add_argument("--min-delta", default=0.25, type=float)
    args = parser.parse_args()

    pose_topic = f"/world/{args.world_name}/actor_control/pose"
    control_service = f"/world/{args.world_name}/actor_control"
    start_service = f"/world/{args.world_name}/actors/{args.actor}/start"

    env = os.environ.copy()
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = (
        args.plugin_path
        + os.pathsep
        + env.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")
    )

    server = subprocess.Popen(
        ["gz", "sim", "-s", "-r", args.world],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    try:
        if not wait_for(lambda: start_service in gz_services(env), timeout=18.0):
            output = server.stdout.read() if server.poll() is not None else ""
            raise RuntimeError(
                f"Timed out waiting for {start_service}.\nServer output:\n{output}"
            )

        if not wait_for(lambda: pose_topic in gz_topics(env), timeout=8.0):
            raise RuntimeError(f"Timed out waiting for {pose_topic}")

        initial = sample_pose(env, pose_topic, args.actor, seconds=2)
        started, start_output = request_start(env, control_service, args.actor)
        if not started:
            raise RuntimeError(
                f"Failed to start {args.actor} through {control_service}.\n"
                f"Service output:\n{start_output}"
            )

        time.sleep(args.sample_delay)
        moved = sample_pose(env, pose_topic, args.actor, seconds=2)
        delta = distance_xy(initial, moved)
        if delta < args.min_delta:
            raise RuntimeError(
                f"{args.actor} did not move enough: initial={initial}, moved={moved}, "
                f"delta_xy={delta:.3f}"
            )

        print(
            f"{args.actor} moved {delta:.3f} m: initial={initial}, moved={moved}"
        )
        return 0
    finally:
        server.terminate()
        try:
            server.wait(timeout=5)
        except subprocess.TimeoutExpired:
            server.kill()
            server.wait(timeout=5)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(1)
