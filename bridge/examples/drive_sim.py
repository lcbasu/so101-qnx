"""Drive ``scsbus-bridge --sim`` end to end the way LeRobot does, for demos and the video.

Uses Feetech's own SDK (``scservo_sdk``, what LeRobot's FeetechMotorsBus wraps) over TCP:

    bridge/scsbus-bridge --sim -l 6101 -w 8101 &       # console: http://localhost:8101
    uv run --no-project --with feetech-servo-sdk --with pyserial \\
        python bridge/examples/drive_sim.py --bridge-pid $!

Walks every console state: live motion, a goal clamped to the joint limit, a refused ID
write, servo 4 going silent and coming back (SIGUSR2), a driver kill mid-motion (SIGUSR1),
and the rest pose when the client leaves.
"""

from __future__ import annotations

import argparse
import os
import signal
import time

import scservo_sdk as scs
import serial

ADDR_ID = 5
ADDR_GOAL = 42
ADDR_PRESENT = 56
IDS = (1, 2, 3, 4, 5, 6)
ELBOW = 3


class TcpPort(scs.PortHandler):
    """The SDK's port handler on a TCP socket instead of a USB serial port."""

    ser = None

    def setupPort(self, cflag_baud):  # noqa: N802 (SDK method name)
        if self.ser is None:
            self.ser = serial.serial_for_url(self.port_name, timeout=0)
        self.is_open = True
        self.tx_time_per_byte = (1000.0 / self.baudrate) * 10.0
        return True

    def clearPort(self):  # noqa: N802
        # A reply that lands after the SDK gave up would shift every later reply.
        self.ser.reset_input_buffer()

    def getCFlagBaud(self, baud):  # noqa: N802
        return baud


class Arm:
    def __init__(self, url: str) -> None:
        self.port = TcpPort(url)
        if not (self.port.openPort() and self.port.setBaudRate(1_000_000)):
            raise SystemExit(f"cannot open {url}")
        self.ph = scs.PacketHandler(0)

    def positions(self) -> dict[int, int]:
        group = scs.GroupSyncRead(self.port, self.ph, ADDR_PRESENT, 2)
        for servo_id in IDS:
            group.addParam(servo_id)
        group.txRxPacket()
        return {
            servo_id: group.getData(servo_id, ADDR_PRESENT, 2)
            for servo_id in IDS
            if group.isAvailable(servo_id, ADDR_PRESENT, 2)
        }

    def move(self, goals: dict[int, int]) -> None:
        group = scs.GroupSyncWrite(self.port, self.ph, ADDR_GOAL, 2)
        for servo_id, ticks in goals.items():
            group.addParam(servo_id, [ticks & 0xFF, ticks >> 8])
        group.txPacket()

    def follow(self, goals: dict[int, int], seconds: float) -> dict[int, int]:
        """Stream the goals at ~100 Hz, as a teleop loop does, and return the last reading."""
        seen: dict[int, int] = {}
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.move(goals)
            seen = self.positions() or seen
            time.sleep(0.01)
        return seen

    def ping(self, servo_id: int) -> str:
        _, result, _ = self.ph.ping(self.port, servo_id)
        return "answers" if result == scs.COMM_SUCCESS else "no reply"

    def write_id(self, servo_id: int, new_id: int) -> int:
        _, error = self.ph.write1ByteTxRx(self.port, servo_id, ADDR_ID, new_id)
        return error


def step(text: str) -> None:
    print(f"\n== {text}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--url", default="socket://127.0.0.1:6101")
    parser.add_argument("--bridge-pid", type=int, required=True)
    parser.add_argument("--pause", type=float, default=2.0, help="seconds to hold each state")
    args = parser.parse_args()
    arm = Arm(args.url)

    step("connected; every servo answers")
    print({servo_id: arm.ping(servo_id) for servo_id in IDS}, arm.positions())

    step("live: move shoulder_lift, elbow and gripper")
    print(arm.follow({2: 1800, ELBOW: 2600, 6: 2400}, args.pause))

    step("limit: ask the elbow for 4000; the driver clamps it to 3010")
    print("elbow:", arm.follow({ELBOW: 4000}, args.pause).get(ELBOW))

    step("refused: rewrite servo 3's ID")
    print("status error byte:", arm.write_id(ELBOW, 9), "(2 = refused, see the event log)")

    step("servo 4 stops answering (SIGUSR2)")
    os.kill(args.bridge_pid, signal.SIGUSR2)
    time.sleep(0.3)
    print("servo 4", arm.ping(4), "| elbow keeps its goal:", arm.follow({ELBOW: 2300}, args.pause))
    os.kill(args.bridge_pid, signal.SIGUSR2)
    print("servo 4 healed:", arm.follow({ELBOW: 2300}, args.pause))

    step("kill the driver mid-motion (SIGUSR1); the arm holds, then carries on")
    arm.move({ELBOW: 1300})
    time.sleep(0.4)
    os.kill(args.bridge_pid, signal.SIGUSR1)
    print("elbow:", arm.follow({ELBOW: 1300}, args.pause).get(ELBOW))

    step("client leaves; the driver eases to the rest pose and drops torque")
    arm.port.closePort()
    time.sleep(args.pause)
    print("done: watch the console")


if __name__ == "__main__":
    main()
