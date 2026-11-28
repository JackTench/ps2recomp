#!/usr/bin/env python3
"""Send commands to a runtime started with PS2X_CONTROL=<socket path>.

Usage:
  ps2ctl.py [-s SOCKET] "pause" "press cross 6" "step 30" "shot /tmp/a.png"
  echo "status" | ps2ctl.py [-s SOCKET]

Each command prints its reply line. Exits 1 if any reply is an error, 2 if the
runtime cannot be reached. The socket defaults to $PS2X_CONTROL. Send "help"
for the command list.
"""
import argparse
import os
import socket
import sys


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("-s", "--socket", default=os.environ.get("PS2X_CONTROL"), help="control socket path")
    parser.add_argument("-t", "--timeout", type=float, default=180.0, help="seconds to wait for each reply")
    parser.add_argument("commands", nargs="*", help="commands; read from stdin when omitted")
    args = parser.parse_args()

    if not args.socket:
        print("ps2ctl: no socket (pass -s or set PS2X_CONTROL)", file=sys.stderr)
        return 2
    commands = args.commands or [line.strip() for line in sys.stdin if line.strip()]

    try:
        conn = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        conn.settimeout(args.timeout)
        conn.connect(args.socket)
    except OSError as error:
        print(f"ps2ctl: cannot connect to {args.socket}: {error}", file=sys.stderr)
        return 2

    failed = False
    reader = conn.makefile("r", encoding="utf-8", newline="\n")
    with conn:
        for command in commands:
            conn.sendall((command + "\n").encode())
            try:
                reply = reader.readline().rstrip("\n")
            except socket.timeout:
                print(f"ps2ctl: no reply to '{command}' within {args.timeout:g}s", file=sys.stderr)
                return 2
            if not reply:
                print("ps2ctl: connection closed", file=sys.stderr)
                return 2
            print(reply, flush=True)
            failed |= reply.startswith("err")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
