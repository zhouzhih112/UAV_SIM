#!/usr/bin/env python3
"""Replay a MATLAB-exported JSON task file to task_dispatcher_node."""

import argparse
import json
import socket
import sys


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("json_file", help="Path to aco_paths.json")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", default=15000, type=int)
    parser.add_argument("--timeout", default=10.0, type=float)
    args = parser.parse_args()

    with open(args.json_file, "r", encoding="utf-8") as stream:
        payload = json.load(stream)
    wire_data = (json.dumps(payload, separators=(",", ":")) + "\n").encode(
        "utf-8")

    with socket.create_connection((args.host, args.port), args.timeout) as sock:
        sock.sendall(wire_data)
        response = sock.makefile("rb").readline()
    if not response:
        print("dispatcher closed without a response", file=sys.stderr)
        return 1
    decoded = json.loads(response.decode("utf-8"))
    print(json.dumps(decoded, ensure_ascii=False, indent=2))
    return 0 if decoded.get("ok") else 1


if __name__ == "__main__":
    raise SystemExit(main())
