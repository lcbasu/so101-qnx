"""Command line: ``python3 -m so101_bridge -l 6101 -w 8101 --root /dev/so101``.

Starts the LeRobot-facing bus on TCP ``--listen``, the console on HTTP ``--web`` and the
/dev/so101 poller. ``--sim`` swaps the driver for an in-memory arm so everything runs on a
laptop; in that mode SIGUSR1 restarts the simulated driver and SIGUSR2 toggles a silent servo.
"""

from __future__ import annotations

import argparse
import asyncio
import logging
import os
import signal
import sys
from collections.abc import Sequence

from . import PROGRAM, __version__
from .bus import ServoBus
from .clock import SystemClock
from .dashboard import Dashboard
from .iorunner import IoRunner
from .monitor import Monitor
from .poller import poll_forever
from .server import BridgeServer
from .shadow import CalibrationError, load_calibration
from .sim import SimJointStore
from .store import FsJointStore, JointStore
from .view import ConsoleInfo, build_view

DEFAULT_LISTEN = 6101
DEFAULT_WEB = 8101
DEFAULT_BIND = "0.0.0.0"
DEFAULT_ROOT = "/dev/so101"
DEFAULT_SIM_FAULT_SERVO = 4
IO_TIMEOUT_S = 0.5
MAX_PORT = 65535
EXIT_OK = 0
EXIT_RUNTIME = 1
EXIT_CONFIG = 2


def _port(text: str) -> int:
    try:
        value = int(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"{text!r} is not a port number") from None
    if not 1 <= value <= MAX_PORT:
        raise argparse.ArgumentTypeError(f"port {value} is outside 1..{MAX_PORT}")
    return value


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog=PROGRAM,
        description="LeRobot's Feetech bus over TCP, and a live console, for /dev/so101.",
    )
    parser.add_argument("-l", "--listen", type=_port, default=DEFAULT_LISTEN, help="bus TCP port")
    parser.add_argument("-w", "--web", type=_port, default=DEFAULT_WEB, help="console HTTP port")
    parser.add_argument("--bind", default=DEFAULT_BIND, help="address for the bus port")
    parser.add_argument("--web-bind", default=DEFAULT_BIND, help="address for the console port")
    parser.add_argument("--root", default=DEFAULT_ROOT, help="the driver's directory")
    parser.add_argument("--sim", action="store_true", help="use a simulated arm, no hardware")
    parser.add_argument(
        "--sim-fault-servo",
        type=int,
        default=DEFAULT_SIM_FAULT_SERVO,
        help="servo id that SIGUSR2 silences in --sim mode",
    )
    parser.add_argument(
        "--calibration",
        help="JSON file that keeps LeRobot's calibration across bridge restarts",
    )
    parser.add_argument("--board", help="board name for the console header, e.g. 'Pi 5'")
    parser.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    return parser


def make_logger() -> logging.Logger:
    """Log lines as the mocks show them: ``20:42:18.411 scsbus-bridge: ...``."""
    handler = logging.StreamHandler(sys.stderr)
    handler.setFormatter(logging.Formatter("%(asctime)s.%(msecs)03d %(message)s", "%H:%M:%S"))
    logger = logging.getLogger(PROGRAM)
    logger.handlers[:] = [handler]
    logger.setLevel(logging.INFO)
    logger.propagate = False
    return logger


def _install_sim_signals(sim: SimJointStore, servo_id: int, log: logging.Logger) -> None:
    loop = asyncio.get_running_loop()
    faulted: set[int] = set()

    def toggle_fault() -> None:
        if servo_id in faulted:
            faulted.discard(servo_id)
            sim.heal_servo(servo_id)
            log.info(f"sim: servo {servo_id} answers again")
        else:
            faulted.add(servo_id)
            sim.fail_servo(servo_id)
            log.info(f"sim: servo {servo_id} stopped answering")

    def restart() -> None:
        log.info(f"sim: killing devs-scsbus pid {sim.pid}")
        sim.restart_driver()

    loop.add_signal_handler(signal.SIGUSR1, restart)
    loop.add_signal_handler(signal.SIGUSR2, toggle_fault)
    pid = os.getpid()
    log.info(f"sim: kill -USR1 {pid} restarts the driver")
    log.info(f"sim: kill -USR2 {pid} toggles servo {servo_id} answering")


async def serve(args: argparse.Namespace) -> None:
    log = make_logger()
    clock = SystemClock()
    calibration = load_calibration(args.calibration) if args.calibration else {}
    store: JointStore
    if args.sim:
        sim = SimJointStore(clock)
        store = sim
        _install_sim_signals(sim, args.sim_fault_servo, log)
        log.info("sim: no hardware; /dev/so101 is simulated in memory")
    else:
        store = FsJointStore(args.root)
    monitor = Monitor(log.info, os.getpid())
    bus = ServoBus(log.info, calibration)
    poll_io = IoRunner("so101-poll", IO_TIMEOUT_S)
    goal_io = IoRunner("so101-goal", IO_TIMEOUT_S)
    bridge = BridgeServer(store, monitor, bus, goal_io, clock, log.info, args.calibration)
    info = ConsoleInfo.detect(simulated=args.sim, board=args.board)
    dashboard = Dashboard(lambda: build_view(monitor, info, clock.monotonic_ms()))
    bus_server = await asyncio.start_server(bridge.handle_client, args.bind, args.listen)
    web_server = await asyncio.start_server(dashboard.handle, args.web_bind, args.web)
    log.info(f"{PROGRAM}: LeRobot bus on {args.bind}:{args.listen}, reading {store.root}")
    log.info(f"{PROGRAM}: console on http://{args.web_bind}:{args.web}/")
    try:
        async with bus_server, web_server:
            await asyncio.gather(
                bus_server.serve_forever(),
                web_server.serve_forever(),
                poll_forever(store, monitor, poll_io, clock),
            )
    finally:
        poll_io.shutdown()
        goal_io.shutdown()


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        asyncio.run(serve(args))
    except KeyboardInterrupt:
        return EXIT_OK
    except CalibrationError as err:
        print(f"{PROGRAM}: {err}", file=sys.stderr)
        return EXIT_CONFIG
    except OSError as err:
        print(f"{PROGRAM}: cannot start: {err}", file=sys.stderr)
        return EXIT_RUNTIME
    return EXIT_OK
