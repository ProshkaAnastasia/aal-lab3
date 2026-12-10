import argparse
import math
import random
import time

import serial
from udm import udm


STATUS_ADDR = 0x10000008
COUNT_ADDR = 0x10000010

X_BASE = 0x10000400
Y_BASE = 0x10000800
ANGLE_BASE = 0x10000C00

START = 0x01
DONE = 0x01
BUSY = 0x02
GAP = 0x04

MASK32 = 0xFFFFFFFF
ANGLE_SCALE = 1 << 29

# Константы из cordic_atan2_pipe. Угол хранится в Q3.29.
PI = 1686629713
TWO_PI = 3373259426

ATAN_TABLE = (
    421657428, 248918915, 131521918, 66762579,
    33510843, 16771758, 8387925, 4194219,
    2097141, 1048575, 524288, 262144,
    131072, 65536, 32768, 16384,
    8192, 4096, 2048, 1024,
    512, 256, 128, 64,
    32, 16, 8, 4,
    2, 1, 0, 0,
)


class UdmWithTimeout(udm):
    def connect(self, port, baudrate):
        self.ser = serial.Serial(
            port,
            baudrate,
            bytesize=8,
            timeout=1.0,
            write_timeout=1.0,
        )

    def disconnect(self):
        port = getattr(self, "ser", None)
        if port is not None and port.is_open:
            super().disconnect()


def atan2_cordic_hw(y, x):
    """Повторяет целочисленные операции ядра CORDIC."""
    if x == 0 and y == 0:
        return 0

    angle = 0
    if x < 0:
        x = -x
        y = -y
        angle = PI

    for i, step_angle in enumerate(ATAN_TABLE):
        shifted_x = x >> i
        shifted_y = y >> i

        if y > 0:
            x += shifted_y
            y -= shifted_x
            angle += step_angle
        else:
            x -= shifted_y
            y += shifted_x
            angle -= step_angle

    if angle > PI:
        angle -= TWO_PI
    elif angle < -PI:
        angle += TWO_PI

    return angle & MASK32


def reference_vectors():
    x_values = (-1000, -500, -100, -10, 0, 10, 50, 100, 500, 1000)
    y_values = range(-1000, 1000, 100)

    return [
        (x, y, atan2_cordic_hw(y, x))
        for x in x_values
        for y in y_values
    ]


def signed32(value):
    return value - (1 << 32) if value & (1 << 31) else value


def format_angle(value):
    radians = signed32(value) / ANGLE_SCALE
    degrees = math.degrees(radians)
    return f"0x{value:08X} ({degrees:+.6f}°, {radians:+.9f} рад)"


def read_reg(board, name, address, trace):
    if trace:
        print(f"READ  {name} at 0x{address:08X}", flush=True)

    try:
        value = board.rd32(address) & MASK32
    except Exception as exc:
        detail = str(exc) or type(exc).__name__
        raise RuntimeError(
            f"READ {name} at 0x{address:08X}: {detail}"
        ) from exc

    if trace:
        print(f"  -> 0x{value:08X}", flush=True)

    return value


def write_reg(board, name, address, value, trace):
    value &= MASK32

    if trace:
        print(
            f"WRITE {name} at 0x{address:08X} <- 0x{value:08X}",
            flush=True,
        )

    try:
        board.wr32(address, value)
    except Exception as exc:
        detail = str(exc) or type(exc).__name__
        raise RuntimeError(
            f"WRITE {name} at 0x{address:08X}, "
            f"value=0x{value:08X}: {detail}"
        ) from exc


def wait_done(board, trace):
    deadline = time.monotonic() + 1.0
    status = 0

    while time.monotonic() < deadline:
        status = read_reg(board, "STATUS", STATUS_ADDR, trace)
        if (status & (BUSY | DONE)) == DONE:
            return status
        time.sleep(0.001)

    raise RuntimeError(
        f"CORDIC did not finish. Last STATUS=0x{status:08X}"
    )


def run_batch(board, selected, trace):
    initial_status = read_reg(board, "STATUS", STATUS_ADDR, trace)
    print(f"Initial STATUS=0x{initial_status:08X}", flush=True)

    if initial_status & BUSY:
        raise RuntimeError("CORDIC is already busy before START")

    count = len(selected)
    write_reg(board, "COUNT", COUNT_ADDR, count, trace)

    actual_count = read_reg(board, "COUNT", COUNT_ADDR, trace)
    if actual_count != count:
        raise RuntimeError(
            f"COUNT readback: expected {count}, got {actual_count}"
        )

    for slot, (_, (x, y, _)) in enumerate(selected):
        offset = 4 * slot
        write_reg(board, f"X[{slot}]", X_BASE + offset, x, trace)
        write_reg(board, f"Y[{slot}]", Y_BASE + offset, y, trace)

    print(f"Starting one batch of {count} vectors", flush=True)
    write_reg(board, "START", STATUS_ADDR, START, trace)
    final_status = wait_done(board, trace)
    print(f"Final STATUS=0x{final_status:08X}", flush=True)

    failures = 0

    for slot, (case_number, (x, y, expected)) in enumerate(selected):
        address = ANGLE_BASE + 4 * slot
        actual = read_reg(board, f"ANGLE[{slot}]", address, trace)

        matches = actual == expected
        failures += int(not matches)
        verdict = "PASS" if matches else "FAIL"

        print(
            f"[{slot + 1:03d}/{count}] TEST={case_number:03d}  "
            f"X={x} (0x{x & MASK32:08X})  "
            f"Y={y} (0x{y & MASK32:08X})\n"
            f"  EXPECTED = {format_angle(expected)}\n"
            f"  ACTUAL   = {format_angle(actual)}  {verdict}",
            flush=True,
        )

    gap_detected = bool(final_status & GAP)
    if gap_detected:
        print("FAIL: a clock gap was detected between results", flush=True)

    if failures or gap_detected:
        raise RuntimeError(f"{failures}/{count} angle mismatches")

    print(f"PASS: {count} bit-exact results over USB-UART")
    if count > 1:
        print("PASS: results arrived on consecutive clock cycles (II=1)")


def main():
    parser = argparse.ArgumentParser(
        description="Test a CORDIC batch on Nexys4 DDR over UDM"
    )
    parser.add_argument("port", help="USB-UART port, for example COM5")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--count", type=int, default=10)
    parser.add_argument("--seed", type=int)
    parser.add_argument(
        "--trace", action="store_true", help="print each UDM transaction"
    )
    args = parser.parse_args()

    vectors = reference_vectors()
    if not 1 <= args.count <= len(vectors):
        parser.error(f"--count must be between 1 and {len(vectors)}")

    seed = args.seed
    if seed is None:
        seed = random.SystemRandom().getrandbits(32)

    selected = random.Random(seed).sample(
        list(enumerate(vectors, start=1)), args.count
    )
    print(
        f"Testing {len(selected)} of {len(vectors)} vectors (seed={seed})",
        flush=True,
    )

    try:
        board = UdmWithTimeout(args.port, args.baud)
    except Exception as exc:
        detail = str(exc) or type(exc).__name__
        parser.exit(1, f"FAIL during UDM setup: {detail}\n")

    try:
        run_batch(board, selected, args.trace)
    except RuntimeError as exc:
        parser.exit(1, f"FAIL: {exc}\n")
    finally:
        board.disconnect()


if __name__ == "__main__":
    main()