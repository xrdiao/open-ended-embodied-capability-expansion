"""Client for the authorized simulation socket. Requires Python's standard library."""
import argparse
import base64
import json
import os
from pathlib import Path
import socket


class Robot:
    def __init__(self, endpoint=None):
        self.endpoint = endpoint or os.environ.get("OCE_CONTROL_SOCKET","/run/public/robot.sock")

    def call(self, op, **fields):
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as conn:
            conn.settimeout(15)
            conn.connect(self.endpoint)
            conn.sendall(json.dumps({"op":op,**fields},allow_nan=False).encode()+b"\n")
            with conn.makefile("rb") as response:
                result = json.loads(response.readline())
        if not result["ok"]:
            raise ValueError(result["error"])
        return result["data"]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--socket")
    parser.add_argument("--output",type=Path)
    parser.add_argument("operation",choices=["describe","practice_reset","start","state","frame","document","step","finish"])
    parser.add_argument("fields",nargs="?",default="{}",help="JSON object")
    args = parser.parse_args()
    data = Robot(args.socket).call(args.operation,**json.loads(args.fields))
    if args.output:
        args.output.write_bytes(base64.b64decode(data.pop("data")))
    print(json.dumps(data,ensure_ascii=False,separators=(",",":")))


if __name__=="__main__":
    main()
