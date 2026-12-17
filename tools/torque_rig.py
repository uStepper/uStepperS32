#!/usr/bin/env python3
"""Host-side test and calibration helper for the uStepper S32 torque rig.

Requires pyserial and numpy. The two boards run tools/torqueRig/torqueRig.ino
(identical firmware, lazy initialization via the "I" command).

Examples:
  python tools/torque_rig.py init
  python tools/torque_rig.py position-test --dut COM3 --act COM4
  python tools/torque_rig.py torque-validate --dut COM4 --act COM3 --map tools/calibration/com4_detent.json
  python tools/torque_rig.py position-backdrive --dut COM4 --act COM3
"""
import argparse
import cmath
import json
import math
import os
import re
import threading
import time

import numpy as np
import serial

HARMONICS = [1, 2, 3, 4, 200, 400, 600, 800, 1000]
DETENT_HARMONICS = [200, 400, 600, 800]


def open_port(port):
    s = serial.Serial(port, 115200, timeout=0.05)
    time.sleep(0.15)
    s.reset_input_buffer()
    return s


def cmd(s, text, wait=0.04, n=6000):
    s.reset_input_buffer()
    s.write((text + "\n").encode())
    time.sleep(wait)
    return s.read(n).decode(errors="replace").strip()


def status(s):
    d = cmd(s, "s", 0.04)
    out = {}
    for m in re.finditer(r"([A-Za-z0-9_]+)=([-0-9.]+)", d):
        out[m.group(1)] = float(m.group(2))
    return out


def wait_ready(s, timeout=5.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        st = status(s)
        if st.get("ready", 0) == 1:
            return True
        time.sleep(0.1)
    return False


def init_boards(s3, s4):
    for s in (s3, s4):
        st = status(s)
        if st.get("ready", 0) != 1:
            cmd(s, "I", 0.25)
            time.sleep(1.2)
            s.read(1000)
            wait_ready(s)
        cmd(s, "f", 0.1)
    return status(s3), status(s4)


def rest_and_zero(s_dut, s_act):
    for s in (s_dut, s_act):
        cmd(s, "t0", 0.02)
    time.sleep(0.35)
    cmd(s_dut, "f", 0.08)
    cmd(s_act, "f", 0.08)
    time.sleep(0.15)
    cmd(s_dut, "z")
    cmd(s_act, "z")


def upload_table(s, table):
    if len(table) != 2048:
        raise ValueError("detent table must have 2048 entries")
    cmd(s, "o0", 0.06)
    cmd(s, "C", 0.08)
    for start in range(0, 2048, 16):
        vals = table[start:start + 16]
        s.reset_input_buffer()
        s.write(("T%d," % start + ",".join(str(int(v)) for v in vals) + "\n").encode())
        t0 = time.time()
        buf = b""
        while time.time() - t0 < 0.6:
            buf += s.read(200)
            if b"OK" in buf:
                break
    cmd(s, "Y1", 0.08)


def read_stream(s, out, stop):
    while not stop[0]:
        line = s.readline()
        if line.startswith(b"D "):
            out.append(line.decode(errors="replace").strip())


def capture_sweep(s_stream_a, s_stream_b, s_act, amp, period_ms, cycles, duration_s, hz=200):
    out_a, out_b = [], []
    stop = [False]
    ta = threading.Thread(target=read_stream, args=(s_stream_a, out_a, stop))
    tb = threading.Thread(target=read_stream, args=(s_stream_b, out_b, stop))
    ta.start(); tb.start()
    s_stream_a.write(("q%d\n" % hz).encode())
    s_stream_b.write(("q%d\n" % hz).encode())
    time.sleep(0.1)
    s_act.write(("B%g,%d,%d\n" % (amp, int(period_ms), int(cycles))).encode())
    time.sleep(duration_s)
    s_stream_a.write(b"q0\n"); s_stream_b.write(b"q0\n")
    time.sleep(0.15)
    stop[0] = True
    ta.join(); tb.join()
    return out_a, out_b


def parse_stream(lines):
    rows = []
    for line in lines:
        f = line.split()
        if len(f) >= 10 and f[0] == "D":
            # D ms pos(mdeg) vel(cdeg/s) net(c%) act(c%) comp(c%) raw loop maxloop
            rows.append([float(f[1]), float(f[2]) / 1000.0, float(f[3]) / 100.0,
                         float(f[4]) / 100.0, float(f[5]) / 100.0, float(f[6]) / 100.0,
                         float(f[7])])
    return np.array(rows)


def align_streams(lines3, lines4):
    a3 = parse_stream(lines3); a4 = parse_stream(lines4)
    n = min(len(a3), len(a4))
    off = float(np.median(a3[:n, 0] - a4[:n, 0]))
    t3 = a3[:, 0]; t4 = a4[:, 0] + off
    mask = (t3 >= t4[0]) & (t3 <= t4[-1])
    t = t3[mask]
    d = {
        "t": t,
        "p3": a3[mask, 1], "v3": a3[mask, 2], "net3": a3[mask, 3],
        "act3": a3[mask, 4], "comp3": a3[mask, 5], "raw3": a3[mask, 6],
        "p4": np.interp(t, t4, a4[:, 1]), "v4": np.interp(t, t4, a4[:, 2]),
        "net4": np.interp(t, t4, a4[:, 3]), "act4": np.interp(t, t4, a4[:, 4]),
        "comp4": np.interp(t, t4, a4[:, 5]), "raw4": np.interp(t, t4, a4[:, 6]),
    }
    d["D"] = d["p3"] + d["p4"]
    return d


def fit_harmonics(y, raw, angle_mask, harmonics=HARMONICS):
    ang = np.mod(raw[angle_mask] * 360.0 / 32768.0, 360.0)
    yy = y[angle_mask]
    cols = [np.ones_like(ang)]
    for h in harmonics:
        w = 2.0 * np.pi * h * ang / 360.0
        cols += [np.cos(w), np.sin(w)]
    A = np.vstack(cols).T
    coef, *_ = np.linalg.lstsq(A, yy, rcond=None)
    pred = A @ coef
    rms = float(np.sqrt(np.mean((yy - pred) ** 2)))
    vec = {h: complex(coef[1 + 2 * i], coef[2 + 2 * i]) for i, h in enumerate(harmonics)}
    return vec, rms, float(np.sqrt(np.mean((yy - yy.mean()) ** 2)))


def table_from_harmonics(comp_by_h, size=2048):
    table = []
    for b in range(size):
        ang = (b * 16 + 8) * 360.0 / 32768.0
        val = 0.0
        for h, vc in comp_by_h.items():
            w = 2.0 * np.pi * h * ang / 360.0
            val += vc.real * math.cos(w) + vc.imag * math.sin(w)
        table.append(max(-32768, min(32767, int(round(val * 100.0)))))
    return table


# --------------------------------------------------------------------------
def position_tests(s_dut, s_act, label):
    results = []
    for lim in (20, 40, 60, 100):
        for target in (0.5, -0.5, 5.0, -5.0):
            rest_and_zero(s_dut, s_act)
            cmd(s_dut, "e"); cmd(s_dut, "g3"); cmd(s_dut, "m100")
            cmd(s_dut, "l%d" % lim); cmd(s_dut, "y2"); cmd(s_dut, "p0")
            time.sleep(0.8)
            cmd(s_dut, "p%g" % target, 0.01)
            t0 = time.time(); vals = []
            while time.time() - t0 < 1.5:
                time.sleep(0.04)
                st = status(s_dut)
                vals.append((time.time() - t0, st.get("pos", 0.0), st.get("err", 0.0),
                             st.get("net", 0.0), st.get("act", 0.0), st.get("comp", 0.0),
                             int(st.get("fault", 0))))
            final = vals[-1][1]
            err = final - target
            settle09 = settle045 = None
            for tol, name in ((0.9, "09"), (0.45, "045")):
                tsett = None
                for i in range(len(vals)):
                    if all(abs(v[1] - target) <= tol for v in vals[i:]):
                        tsett = vals[i][0]; break
                if name == "09": settle09 = tsett
                else: settle045 = tsett
            max_net = max(abs(v[3]) for v in vals)
            max_act = max(abs(v[4]) for v in vals)
            fault = vals[-1][6]
            row = dict(limit=lim, target=target, final=final, error=err,
                       settle_09=settle09, settle_045=settle045,
                       max_net=max_net, max_act=max_act, fault=fault)
            results.append(row)
            print("%s l=%3d tgt=%5.1f final=%8.3f err=%7.3f settle09=%s settle045=%s max|net|=%.2f fault=%d" %
                  (label, lim, target, final, err, settle09, settle045, max_net, fault))
    worst_err = max(abs(r["error"]) for r in results)
    n09 = sum(1 for r in results if abs(r["error"]) <= 0.9)
    n045 = sum(1 for r in results if abs(r["error"]) <= 0.45)
    worst_net = max(r["max_net"] for r in results)
    print("%s SUMMARY cases=%d within_half_step=%d within_quarter_step=%d worst_abs_err=%.3f deg max|net|=%.2f%%" %
          (label, len(results), n09, n045, worst_err, worst_net))
    return results


def torque_validate(s_dut, s_act, table, amp=90, period_ms=30000, duration=30.8, outdir=None):
    # setup: actuator position servo, DUT constant torque +40 %
    def setup(comp):
        for s in (s_dut, s_act): cmd(s, "t0", 0.02)
        time.sleep(0.35)
        cmd(s_dut, "f", 0.08); cmd(s_act, "f", 0.08); time.sleep(0.15)
        cmd(s_dut, "o0"); cmd(s_act, "o0")
        cmd(s_dut, "z"); cmd(s_act, "z")
        cmd(s_act, "e"); cmd(s_act, "g3"); cmd(s_act, "m100"); cmd(s_act, "l100"); cmd(s_act, "y2"); cmd(s_act, "p0")
        cmd(s_dut, "e"); cmd(s_dut, "m100"); cmd(s_dut, "y2"); cmd(s_dut, "t40")
        if comp:
            cmd(s_dut, "o1")
        time.sleep(1.2)

    if table is not None:
        cmd(s_dut, "f", 0.08)
        cmd(s_act, "f", 0.08)
        upload_table(s_dut, table)

    # Identify which port is COM3/COM4 for raw key selection.
    setup(False)
    la, lb = capture_sweep(s_dut, s_act, s_act, amp, period_ms, 1, duration)
    d_off = align_streams(la, lb)
    # determine DUT raw key from port order: we called stream_a = DUT, stream_b = ACT,
    # so DUT is board "3" side in align_streams.
    raw_dut_off = d_off["raw3"]
    setup(True)
    la2, lb2 = capture_sweep(s_dut, s_act, s_act, amp, period_ms, 1, duration)
    d_on = align_streams(la2, lb2)
    raw_dut_on = d_on["raw3"]

    res = {}
    for name, d, raw in (("comp_off", d_off, raw_dut_off), ("comp_on", d_on, raw_dut_on)):
        moving = np.abs(d["v3"]) > 0.5
        vec, rms, std = fit_harmonics(d["D"], raw, moving, HARMONICS)
        res[name] = {"vec": vec, "rms": rms, "std": std,
                     "raw_range": (float(raw[moving].min()), float(raw[moving].max()))}
        print("%s: D std=%.4f deg residual_rms=%.4f deg raw_range=(%.0f..%.0f)" %
              (name, std, rms, res[name]["raw_range"][0], res[name]["raw_range"][1]))
        for h in DETENT_HARMONICS:
            print("  h=%d amp=%.4f deg phase=%.1f" %
                  (h, abs(vec[h]), math.degrees(cmath.phase(vec[h]))))
    print("Reduction in detent-order twist ripple:")
    for h in DETENT_HARMONICS:
        a0 = abs(res["comp_off"]["vec"][h]); a1 = abs(res["comp_on"]["vec"][h])
        print("  h=%d off=%.4f on=%.4f reduction=%.1f%%" % (h, a0, a1, 100.0 * (1.0 - a1 / a0) if a0 > 1e-9 else 0.0))
    if outdir:
        os.makedirs(outdir, exist_ok=True)
        np.savez(os.path.join(outdir, "torque_validate.npz"),
                 t_off=d_off["t"], D_off=d_off["D"], raw_off=d_off["raw3"], v_off=d_off["v3"],
                 t_on=d_on["t"], D_on=d_on["D"], raw_on=d_on["raw3"], v_on=d_on["v3"])
    return res


def position_backdrive(s_dut, s_act, amp=24, period_ms=16000, duration=16.8):
    for s in (s_dut, s_act): cmd(s, "t0", 0.02)
    time.sleep(0.35)
    cmd(s_dut, "f", 0.08); cmd(s_act, "f", 0.08); time.sleep(0.15)
    cmd(s_dut, "o0"); cmd(s_act, "o0"); cmd(s_dut, "z"); cmd(s_act, "z")
    # DUT position hold, 40 % strict limit, 2 deg configured yield (auto Kp 20 %/deg)
    cmd(s_dut, "e"); cmd(s_dut, "g3"); cmd(s_dut, "m100"); cmd(s_dut, "l40"); cmd(s_dut, "y2"); cmd(s_dut, "p0")
    # Actuator low-bandwidth manual gain to avoid two-loop interaction on the soft coupling
    cmd(s_act, "e"); cmd(s_act, "m100"); cmd(s_act, "l100"); cmd(s_act, "y20"); cmd(s_act, "k10,0,0"); cmd(s_act, "p0")
    time.sleep(1.0)
    la, lb = capture_sweep(s_dut, s_act, s_act, amp, period_ms, 1, duration)
    d = align_streams(la, lb)
    # DUT is stream_a ("3" side)
    p_dut = d["p3"]; p_act = d["p4"]; net_dut = d["net3"]; err_dut = d["err"] if "err" in d else None
    # Position error = -p_dut because reference is zero
    e = -p_dut
    moving = np.abs(d["v4"]) > 0.2
    plateau = moving & (np.abs(e) > 2.2)
    pos_pl = plateau & (e > 0); neg_pl = plateau & (e < 0)
    def stats(mask):
        if mask.sum() == 0: return None
        return dict(n=int(mask.sum()), net_mean=float(net_dut[mask].mean()),
                    net_min=float(net_dut[mask].min()), net_max=float(net_dut[mask].max()),
                    err_abs_max=float(np.max(np.abs(e[mask]))),
                    twist_mean=float(d["D"][mask].mean()))
    out = {"pos_plateau": stats(pos_pl), "neg_plateau": stats(neg_pl),
           "yield_band": 2.0, "limit": 40.0,
           "net_abs_max": float(np.max(np.abs(net_dut))),
           "max_abs_error": float(np.max(np.abs(e)))}
    print("Position backdrive: max |net| = %.2f %% (limit 40), max |error| = %.2f deg" %
          (out["net_abs_max"], out["max_abs_error"]))
    for k in ("pos_plateau", "neg_plateau"):
        print("  %s: %s" % (k, out[k]))
    return out


def load_map(path):
    d = json.load(open(path))
    return d["table"] if isinstance(d, dict) else d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("command", choices=["init", "position-test", "torque-validate", "position-backdrive"])
    ap.add_argument("--dut", default="COM4")
    ap.add_argument("--act", default="COM3")
    ap.add_argument("--map", default=None)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    s_dut = open_port(args.dut); s_act = open_port(args.act)
    try:
        if args.command == "init":
            print(init_boards(s_dut, s_act))
        elif args.command == "position-test":
            init_boards(s_dut, s_act)
            position_tests(s_dut, s_act, args.dut)
        elif args.command == "torque-validate":
            init_boards(s_dut, s_act)
            table = load_map(args.map) if args.map else None
            torque_validate(s_dut, s_act, table, outdir=args.out)
        elif args.command == "position-backdrive":
            init_boards(s_dut, s_act)
            position_backdrive(s_dut, s_act)
    finally:
        s_dut.close(); s_act.close()


if __name__ == "__main__":
    main()
