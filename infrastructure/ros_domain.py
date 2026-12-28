"""Local Fast DDS domain selection and public runtime connection metadata.

No ROS discovery, process termination, or system configuration changes.
The existing project launch lock serializes callers; the OS can still allocate
a port between the probe and actual DDS startup.
"""
import argparse
import json
import os
from pathlib import Path
import re
import shlex
import socket
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
DDS_OVERRIDES = ("FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE",
                 "RMW_FASTRTPS_USE_QOS_FROM_XML", "ROS_DISCOVERY_SERVER")
CONNECTIONS = ROOT / "workspaces" / ".ros_connections"


def parse_domain(value):
    if not re.fullmatch(r"[0-9]+", str(value)) or not 0 <= int(value) <= 232:
        raise ValueError("ROS domain must be a decimal integer in 0..232")
    return int(value)


def domain_ports(domain):
    base = 7400 + 250 * parse_domain(domain)
    return (base, base + 1, *range(base + 10, base + 250))


def ephemeral_range():
    try:
        lo, hi = map(int, Path("/proc/sys/net/ipv4/ip_local_port_range").read_text().split())
        if 1 <= lo <= hi <= 65535:
            return lo, hi
    except (OSError, ValueError):
        pass
    # Conservative Linux default if the proc sysctl cannot be read.
    return 32768, 60999


def overlaps_ephemeral(domain, bounds):
    ports = domain_ports(domain)
    return ports[0] <= bounds[1] and ports[-1] >= bounds[0]


def occupied_ports(domain):
    busy = []
    held = []
    try:
        for port in domain_ports(domain):
            probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                probe.bind(("0.0.0.0", port))
                held.append(probe)
            except OSError:
                probe.close()
                busy.append(port)
    finally:
        for probe in held:
            probe.close()
    return busy


def choose_domain(preferred=87, explicit=None):
    """An explicit project override is strict; an ordinary preference is not."""
    preferred = parse_domain(preferred)
    if explicit is not None:
        d = parse_domain(explicit)
        busy = occupied_ports(d)
        if busy:
            raise RuntimeError(f"Requested ROS domain {d} occupied UDP ports {busy}")
        return d
    bounds = ephemeral_range()
    ordered = dict.fromkeys([preferred, *range(80, 102), *range(79, -1, -1), *range(102, 233)])
    for d in ordered:
        if not overlaps_ephemeral(d, bounds) and not occupied_ports(d):
            return d
    raise RuntimeError("No free ROS domain outside the OS ephemeral UDP range; no processes changed")


def runtime_env(domain):
    return {"ROS_DOMAIN_ID": str(parse_domain(domain)), "ROS_LOCALHOST_ONLY": "1",
            "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp"}


def scene_connection(scene):
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]*", scene):
        raise ValueError("Invalid scene ID")
    return CONNECTIONS / (scene + ".json")


def atomic_json(path, payload):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=".ros_connection_", dir=path.parent)
    try:
        with os.fdopen(fd, "w") as out:
            json.dump(payload, out, indent=2)
            out.write("\n")
        os.replace(tmp, path)
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)


def publish_connection(path, launch):
    # Only public connection fields: never expose model, evaluator or scene truth.
    obj = {"schema": "robot_ros_connection_v1", "run": launch["run"],
           "ros_domain_id": parse_domain(launch["ros_domain_id"]),
           "pid": int(launch["pid"]), "pid_start_ticks": str(launch["pid_start_ticks"]),
           "ros_localhost_only": True, "rmw_implementation": "rmw_fastrtps_cpp"}
    atomic_json(path, obj)
    return obj


def read_connection(path):
    try:
        obj = json.loads(Path(path).read_text())
        if obj.get("schema") != "robot_ros_connection_v1":
            raise ValueError("Unknown connection schema")
        pid = int(obj["pid"])
        if pid <= 1:
            raise ValueError("Invalid PID")
        stat = (Path("/proc") / str(pid) / "stat").read_text().rsplit(")", 1)[1].split()
        if stat[0] == "Z" or stat[19] != str(obj["pid_start_ticks"]):
            raise ValueError("Stale driver identity")
        parse_domain(obj["ros_domain_id"])
        return obj
    except (OSError, ValueError, KeyError, IndexError, TypeError) as exc:
        raise RuntimeError("No live robot connection; start the authorized run first") from exc


def client_script(connection, *, relative=False):
    # Each generated workspace owns its binding, or reads the shared scene binding.
    path = ('"$_robot_workspace/.ros_connection.json"' if relative
            else shlex.quote(str(connection)))
    return ('# Source after the authorized driver has started.\n'
            '_robot_workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"\n'
            f'source {shlex.quote(str(ROOT / "env.sh"))} || return 1\n'
            'unset ROS_DOMAIN_ID ' + ' '.join(DDS_OVERRIDES) + '\n'
            f'_robot_domain="$(python {shlex.quote(str(Path(__file__).resolve()))} client {path})" || return 1\n'
            'export ROS_DOMAIN_ID="$_robot_domain" ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp\n'
            'export ROS_LOG_DIR="$_robot_workspace/.roslog"\n'
            'unset _robot_workspace _robot_domain\n')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sp = p.add_subparsers(dest="action", required=True)
    a = sp.add_parser("client")
    a.add_argument("connection", type=Path)
    a = sp.add_parser("select")
    a.add_argument("--preferred", type=int, default=87)
    a = sp.add_parser("check")
    a.add_argument("domain", type=int)
    args = p.parse_args()
    try:
        if args.action == "client":
            print(read_connection(args.connection)["ros_domain_id"])
        elif args.action == "select":
            print(choose_domain(args.preferred, os.environ.get("FRANKA_ROS_DOMAIN_ID")))
        else:
            print(json.dumps({"domain": args.domain, "occupied_ports": occupied_ports(args.domain),
                              "ephemeral_overlap": overlaps_ephemeral(args.domain, ephemeral_range())}))
    except (RuntimeError, ValueError, OSError) as exc:
        p.exit(1, str(exc) + "\n")


if __name__ == "__main__":
    main()
