"""Command-line tool for poking tank_fw by hand.

Examples:
    robot-tank status
    robot-tank move 300 300 --hold 2
    robot-tank raw "B SCL"
    robot-tank --port wall-e.local status    # over Wi-Fi, through robot-tank-bridge
"""

from __future__ import annotations

import argparse
import os
import sys
import time

from .tank import Tank, TankError, TankTimeout

DEFAULT_PORT = os.environ.get("ROBOT_TANK_PORT", "/dev/ttyTank")


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(prog="robot-tank", description=__doc__.splitlines()[0])
    p.add_argument(
        "--port",
        default=DEFAULT_PORT,
        help=f"serial port or tcp://host[:port] of the bridge (default {DEFAULT_PORT})",
    )
    sub = p.add_subparsers(dest="cmd", required=True)

    sub.add_parser("ping")
    sub.add_parser("version")
    sub.add_parser("status")
    sub.add_parser("config")
    sub.add_parser("battery")
    sub.add_parser("stop")
    sub.add_parser("estop")

    mv = sub.add_parser("move", help="set target speeds, -1000..1000")
    mv.add_argument("left", type=int)
    mv.add_argument("right", type=int)
    mv.add_argument(
        "--hold",
        type=float,
        default=0.0,
        help="keep sending keepalives for N seconds, then stop smoothly",
    )

    raw = sub.add_parser("raw", help="send a raw protocol line")
    raw.add_argument("line")

    args = p.parse_args(argv)

    try:
        with Tank.open(args.port) as tank:
            if args.cmd == "ping":
                tank.ping()
                print("PONG")
            elif args.cmd == "version":
                print(tank.version())
            elif args.cmd == "status":
                print(tank.status())
            elif args.cmd == "config":
                print(tank.config())
            elif args.cmd == "battery":
                b = tank.battery()
                print(f"{b.volts:.3f} V (block {b.block_mv} mV)")
                try:
                    c = tank.current()
                except TankError as e:
                    if e.code != "CMD":  # firmware before 0.5.0 has no I command
                        raise
                else:
                    over = ", ABOVE THE MEASURING RANGE" if c.over else ""
                    print(f"{c.amps:.3f} A (block {c.block_ma} mA{over})")
            elif args.cmd == "stop":
                tank.stop()
            elif args.cmd == "estop":
                tank.estop()
            elif args.cmd == "move":
                tank.move(args.left, args.right)
                if args.hold > 0:
                    # Keepalive well inside the default 500 ms failsafe window
                    end = time.monotonic() + args.hold
                    while time.monotonic() < end:
                        time.sleep(0.2)
                        tank.ping()
                    tank.stop()
            elif args.cmd == "raw":
                print(tank.command(args.line))
            for ev in tank.events:
                print(ev, file=sys.stderr)
    except (TankError, TankTimeout) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
