#!/usr/bin/env python3
"""Host-side bench helper for tools/compliantTrimBench (uStepper S32 on COM4).

Subcommands:
  info                      print calibration and status lines
  reset [--wait-ready]      reset the MCU once and print the boot calibration
  cal [--runs N] [--out F]  repeat reset/calibration and report pass/fail + dp/dn
  noise [--out F]           freewheel the motor and capture raw encoder motion
  hold [--out F] [--summary F] [--pre "cmd;cmd"] [--targets a,b,c]
                            configure, then command a target sequence while
                            recording 100 Hz telemetry and steady-state metrics

The board sketch is tools/compliantTrimBench/compliantTrimBench.ino.
"""
import argparse
import csv
import math
import os
import sys
import time

import serial

PORT = "COM4"
BAUD = 115200


def open_port(timeout=6.0):
    t0 = time.time()
    last = None
    while time.time() - t0 < timeout:
        try:
            s = serial.Serial(PORT, BAUD, timeout=0.1)
            time.sleep(0.25)
            s.reset_input_buffer()
            return s
        except Exception as e:  # device re-enumerating
            last = e
            time.sleep(0.2)
    raise RuntimeError(f"could not open {PORT}: {last}")


def read_text(s, seconds):
    out = b""
    t0 = time.time()
    while time.time() - t0 < seconds:
        try:
            out += s.read(4096)
        except Exception:
            break
    return out.decode(errors="replace")


def query(s, cmd, wait=0.35):
    s.write((cmd + "\n").encode())
    time.sleep(wait)
    return read_text(s, 0.15)


def field(text, key, default=None):
    for tok in text.replace("\r", " ").split():
        if tok.startswith(key + "="):
            return tok.split("=", 1)[1]
    return default


def parse_status(text):
    line = ""
    for l in text.splitlines():
        if l.startswith("status "):
            line = l
    if not line:
        return None
    out = {}
    for tok in line.split()[1:]:
        if "=" in tok:
            k, v = tok.split("=", 1)
            try:
                out[k] = float(v)
            except ValueError:
                out[k] = v
    return out


def parse_cal(text):
    line = ""
    for l in text.splitlines():
        if l.startswith("cal "):
            line = l
    if not line:
        return None
    out = {}
    for tok in line.split()[1:]:
        if "=" in tok:
            k, v = tok.split("=", 1)
            try:
                out[k] = float(v)
            except ValueError:
                out[k] = v
    return out


def reset_collect(boot_wait=2.1, collect_timeout=5.0):
    """Send 'r', wait for re-enumeration/boot, return the text seen after boot."""
    s = None
    try:
        s = open_port()
        s.write(b"r\n")
        time.sleep(0.05)
    except Exception:
        pass
    finally:
        if s is not None:
            try:
                s.close()
            except Exception:
                pass
    time.sleep(boot_wait)
    t0 = time.time()
    text = ""
    while time.time() - t0 < collect_timeout:
        try:
            s = open_port(timeout=2.0)
            text += read_text(s, 0.7)
            s.close()
            if "status " in text and "cal " in text:
                break
        except Exception:
            time.sleep(0.25)
    return text


def ensure_ready(max_tries=8, verbose=True):
    last = None
    for i in range(max_tries):
        try:
            s = open_port()
            txt = query(s, "c")
            stxt = query(s, "s")
            s.close()
            cal = parse_cal(txt)
            st = parse_status(stxt)
            if cal and st and int(cal.get("ready", 0)) == 1:
                return cal, st
        except Exception as e:
            last = e
            time.sleep(0.5)
        if verbose:
            print(f"not ready, resetting ({i + 1}/{max_tries})", file=sys.stderr)
        text = reset_collect()
        cal = parse_cal(text)
        st = parse_status(text)
        if cal and st and int(cal.get("ready", 0)) == 1:
            return cal, st
    raise RuntimeError(f"board never became torque-ready: {last}")


def parse_rows(text):
    rows = []
    for line in text.replace("\r", "").split("\n"):
        if not line.startswith("$"):
            continue
        try:
            rows.append([float(x) for x in line[1:].split(",")])
        except ValueError:
            pass
    return rows


def run_stream(s, duration, actions=(), rate=1):
    """Start telemetry (rate 1 = 100 Hz, 2 = 500 Hz), run actions, return rows."""
    actions = sorted(actions, key=lambda a: a[0])
    s.reset_input_buffer()
    s.write(f"q{rate}\n".encode())
    t0 = time.time()
    buf = b""
    rows = []
    ai = 0
    while True:
        now = time.time() - t0
        while ai < len(actions) and now >= actions[ai][0]:
            s.write((actions[ai][1] + "\n").encode())
            ai += 1
        if now >= duration:
            break
        try:
            chunk = s.read(8192)
        except Exception:
            chunk = b""
        if chunk:
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                if line.startswith(b"$"):
                    try:
                        rows.append([float(x) for x in line[1:].decode().split(",")])
                    except ValueError:
                        pass
        else:
            time.sleep(0.001)
    s.write(b"q0\n")
    time.sleep(0.25)
    try:
        buf += s.read(65536)
    except Exception:
        pass
    for line in buf.replace(b"\r", b"").split(b"\n"):
        if line.startswith(b"$"):
            try:
                rows.append([float(x) for x in line[1:].decode().split(",")])
            except ValueError:
                pass
    return rows


COLUMNS = ["t_ms", "pos_deg", "ref_deg", "target_deg", "vel_deg_s", "torque_pct",
           "act_pct", "comp_pct", "integral_pct", "hold", "fault",
           "trim_state", "trim_bias_pct", "damp_vel_deg_s"]


def save_rows(path, rows):
    if not path:
        return
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLUMNS)
        w.writerows(rows)


def mean(xs):
    return sum(xs) / len(xs) if xs else float("nan")


def std(xs):
    if len(xs) < 2:
        return 0.0
    m = mean(xs)
    return math.sqrt(sum((x - m) ** 2 for x in xs) / (len(xs) - 1))


def rms(xs):
    return math.sqrt(mean([x * x for x in xs])) if xs else float("nan")


def summarize_dwells(rows, targets, dwell, pre_time, steady):
    """Split the stream into dwell windows and compute steady-state metrics."""
    if not rows:
        return []
    t0 = rows[0][0]
    summary = []
    for i, tgt in enumerate(targets):
        t_start = pre_time + i * dwell + max(0.0, dwell - steady)
        t_end = pre_time + (i + 1) * dwell
        seg = [r for r in rows if t_start <= (r[0] - t0) / 1000.0 < t_end]
        if not seg:
            continue
        pos = [r[1] for r in seg]
        err = [tgt - r[1] for r in seg]
        vel = [r[4] for r in seg]
        tq = [r[5] for r in seg]
        hold = [r[9] for r in seg]
        toggles = sum(1 for a, b in zip(hold, hold[1:]) if a != b)
        tstate = [int(r[11]) for r in seg if len(r) > 11]
        trim_pulses = sum(1 for a, b in zip(tstate, tstate[1:]) if a != 1 and b == 1)
        summary.append({
            "target_deg": tgt,
            "n": len(seg),
            "pos_mean_deg": mean(pos),
            "err_mean_deg": mean(err),
            "err_rms_deg": rms(err),
            "err_max_deg": max(abs(x) for x in err),
            "pos_std_deg": std(pos),
            "pos_pp_deg": max(pos) - min(pos),
            "vel_rms_deg_s": rms(vel),
            "torque_std_pct": std(tq),
            "torque_maxabs_pct": max(abs(x) for x in tq),
            "hold_toggles": toggles,
            "hold_fraction": mean(hold),
            "trim_pulses": trim_pulses,
        })
    return summary


def print_summary(summary):
    if not summary:
        print("no data")
        return
    print(f"{'target':>8} {'errMean':>8} {'errRMS':>8} {'errMax':>8} {'posStd':>8} "
          f"{'posPP':>8} {'velRMS':>8} {'TqStd':>7} {'TqMax':>7} {'holdChg':>7} {'hold%':>6} {'trimP':>5}")
    for r in summary:
        print(f"{r['target_deg']:8.2f} {r['err_mean_deg']:8.3f} {r['err_rms_deg']:8.3f} "
              f"{r['err_max_deg']:8.3f} {r['pos_std_deg']:8.3f} {r['pos_pp_deg']:8.3f} "
              f"{r['vel_rms_deg_s']:8.2f} {r['torque_std_pct']:7.2f} "
              f"{r['torque_maxabs_pct']:7.2f} {r['hold_toggles']:7d} "
              f"{100 * r['hold_fraction']:6.1f} {r.get('trim_pulses', 0):5d}")
    # Aggregate across all target dwells.
    n = len(summary)
    print(f"MEAN over {n} targets: |errMean|={mean([abs(r['err_mean_deg']) for r in summary]):.3f} deg  "
          f"errRMS={mean([r['err_rms_deg'] for r in summary]):.3f} deg  "
          f"posStd={mean([r['pos_std_deg'] for r in summary]):.3f} deg  "
          f"velRMS={mean([r['vel_rms_deg_s'] for r in summary]):.2f} deg/s  "
          f"TqStd={mean([r['torque_std_pct'] for r in summary]):.2f} %  "
          f"holdToggles={sum(r['hold_toggles'] for r in summary)}")


def cmd_info(_args):
    s = open_port()
    try:
        print(query(s, "c").strip())
        print(query(s, "s").strip())
    finally:
        s.close()


def cmd_reset(args):
    text = reset_collect()
    cal = parse_cal(text)
    st = parse_status(text)
    print("cal", cal)
    print("status", st)
    if args.wait_ready and (not cal or int(cal.get("ready", 0)) != 1):
        cal, st = ensure_ready()
        print("ready after retry:", cal)


def cmd_cal(args):
    rows = []
    for i in range(args.runs):
        text = reset_collect()
        cal = parse_cal(text)
        if cal is None:
            cal = {"ready": -1, "fault": -1}
        rows.append({
            "run": i + 1,
            "ready": int(cal.get("ready", -1)),
            "fault": int(cal.get("fault", -1)),
            "r0": int(cal.get("r0", -1)),
            "rp": int(cal.get("rp", -1)),
            "rn": int(cal.get("rn", -1)),
            "dp": int(cal.get("dp", 0)),
            "dn": int(cal.get("dn", 0)),
            "dpDeg": float(cal.get("dpDeg", 0.0)),
            "dnDeg": float(cal.get("dnDeg", 0.0)),
        })
        r = rows[-1]
        print(f"run {r['run']:2d}: ready={r['ready']} fault={r['fault']} "
              f"r0={r['r0']} rp={r['rp']} rn={r['rn']} dp={r['dp']} dn={r['dn']} "
              f"({r['dpDeg']:.3f} / {r['dnDeg']:.3f} deg)")
        if args.wait_ready and r["ready"] != 1:
            cal2, _ = ensure_ready()
            print("  re-armed ready:", cal2)
    ok = sum(1 for r in rows if r["ready"] == 1)
    print(f"passed {ok}/{len(rows)}")
    if args.out:
        os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
        with open(args.out, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)


def cmd_noise(args):
    cal, st = ensure_ready()
    s = open_port()
    try:
        if int(st.get("out", 0)) != 1:
            query(s, "e")
        query(s, "f", 0.3)
        query(s, "q0", 0.2)
        rows = run_stream(s, args.seconds)
        query(s, "e", 0.3)
        query(s, "z", 0.2)
        query(s, "p0", 0.3)
    finally:
        s.close()
    save_rows(args.out, rows)
    pos = [r[1] for r in rows]
    vel = [r[4] for r in rows]
    transitions = sum(1 for a, b in zip(pos, pos[1:]) if abs(a - b) > 1e-6)
    if pos:
        print(f"freewheel n={len(pos)} pos mean={mean(pos):.4f} deg std={std(pos):.4f} "
              f"ptp={max(pos) - min(pos):.4f} deg changes={transitions} "
              f"velRMS={rms(vel):.2f} velMax={max(abs(v) for v in vel):.2f} deg/s")
    print("cal", cal)


def cmd_hold(args):
    cal, st = ensure_ready()
    targets = [float(x) for x in args.targets.split(",") if x.strip()]
    pre_cmds = [c.strip() for c in args.pre.split(";") if c.strip()] if args.pre else []
    s = open_port()
    try:
        if int(st.get("out", 0)) != 1:
            query(s, "e", 0.3)
        for c in pre_cmds:
            query(s, c, 0.15)
        query(s, "z", 0.2)
        query(s, "p0", 0.2)
        query(s, "q0", 0.1)
        # Pre-roll, then one target every dwell seconds.
        pre_time = 0.4
        actions = [(pre_time + i * args.dwell, f"p{t:.5f}") for i, t in enumerate(targets)]
        rows = run_stream(s, pre_time + len(targets) * args.dwell + 0.25, actions, args.rate)
        query(s, "s", 0.3)
    finally:
        s.close()
    save_rows(args.out, rows)
    summary = summarize_dwells(rows, targets, args.dwell, pre_time, args.steady)
    print(f"cal ready={cal.get('ready')} fault={cal.get('fault')} pre='{';'.join(pre_cmds)}' "
          f"targets={targets} dwell={args.dwell}s steady={args.steady}s rows={len(rows)}")
    print_summary(summary)
    if args.summary:
        os.makedirs(os.path.dirname(os.path.abspath(args.summary)), exist_ok=True)
        with open(args.summary, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(summary[0].keys()))
            w.writeheader()
            w.writerows(summary)
    query_status = None
    if rows:
        query_status = rows[-1]
    if query_status:
        print(f"last sample: pos={query_status[1]:.3f} target={query_status[3]:.3f} "
              f"torque={query_status[5]:.2f} hold={int(query_status[9])}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("info")
    p.set_defaults(func=cmd_info)

    p = sub.add_parser("reset")
    p.add_argument("--wait-ready", action="store_true")
    p.set_defaults(func=cmd_reset)

    p = sub.add_parser("cal")
    p.add_argument("--runs", type=int, default=8)
    p.add_argument("--out")
    p.add_argument("--wait-ready", action="store_true")
    p.set_defaults(func=cmd_cal)

    p = sub.add_parser("noise")
    p.add_argument("--seconds", type=float, default=4.0)
    p.add_argument("--out")
    p.set_defaults(func=cmd_noise)

    p = sub.add_parser("hold")
    p.add_argument("--out")
    p.add_argument("--summary")
    p.add_argument("--pre", default="l40;y2;g3;b0.15,0.30;v5,10")
    p.add_argument("--targets", default="4.25,7.1,9.8,13.3,16.0,19.4")
    p.add_argument("--dwell", type=float, default=3.0)
    p.add_argument("--steady", type=float, default=1.6)
    p.add_argument("--rate", type=int, choices=[1, 2], default=1,
                   help="1 = 100 Hz telemetry, 2 = 500 Hz")
    p.set_defaults(func=cmd_hold)

    args = ap.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
