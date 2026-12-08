#!/usr/bin/env python3
"""Minimal host test helper for examples/torqueControlTest (uStepper S32).

Usage:
  python tools/torque_serial.py status
  python tools/torque_serial.py move 10
  python tools/torque_serial.py torque 20 0.2
  python tools/torque_serial.py stream 3
  python tools/torque_serial.py cogcal
"""
import sys
import time
import serial

PORT = "COM3"
BAUD = 115200


def open_port():
    ser = serial.Serial(PORT, BAUD, timeout=1)
    time.sleep(0.4)
    ser.reset_input_buffer()
    return ser


def send(ser, cmd, wait=0.3):
    ser.reset_input_buffer()
    ser.write((cmd + "\n").encode())
    time.sleep(wait)
    return ser.read_all().decode(errors="replace")


def stream(ser, seconds, cmd=None):
    if cmd:
        ser.write((cmd + "\n").encode())
        time.sleep(0.05)
    ser.write(b"q1\n")
    time.sleep(0.05)
    t0 = time.time()
    rows = []
    while time.time() - t0 < seconds:
        line = ser.readline().decode(errors="replace").strip()
        if line and line[0].isdigit():
            try:
                rows.append([float(x) for x in line.split(",")])
            except ValueError:
                pass
    ser.write(b"q0\n")
    return rows


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return
    cmd = sys.argv[1]
    ser = open_port()
    try:
        if cmd == "status":
            print(send(ser, "s", 0.5))
            print(send(ser, "d", 0.5))
        elif cmd == "move":
            deg = float(sys.argv[2])
            send(ser, "t0")
            send(ser, "z", 0.2)
            print(send(ser, f"p{deg}", 1.0))
            print(send(ser, "s", 0.4))
        elif cmd == "torque":
            pct = float(sys.argv[2])
            dur = float(sys.argv[3]) if len(sys.argv) > 3 else 0.2
            send(ser, "t0", 0.2)
            send(ser, "z", 0.2)
            rows = stream(ser, dur + 0.6, f"t{pct}")
            send(ser, "t0")
            if rows:
                print(f"n={len(rows)} pos {rows[0][1]:.3f} -> {rows[-1][1]:.3f} deg, "
                      f"max |torque| {max(abs(r[3]) for r in rows):.1f}%")
        elif cmd == "stream":
            seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0
            for r in stream(ser, seconds):
                print(",".join(f"{x:.3f}" for x in r))
        elif cmd == "cogcal":
            print(send(ser, "t0"))
            print("calibrating (this takes about 60 s)...")
            ser.write(b"c\n")
            t0 = time.time()
            while time.time() - t0 < 120:
                line = ser.readline().decode(errors="replace").strip()
                if line:
                    print(f"[{time.time()-t0:5.1f}s] {line}")
                if "calibration OK" in line or "calibration FAILED" in line:
                    break
        else:
            print(__doc__)
    finally:
        ser.close()


if __name__ == "__main__":
    main()
