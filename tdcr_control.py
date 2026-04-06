#!/usr/bin/env python3
# TDCR cable controller — 9 cables (3 sections × 3 tendons). Run while SOFA plays tdcr.py.
#
#   cd ...\SOFA_v25.12.00_Win64\sofa_tdcr
#   python tdcr_control.py
#
# Windows (single key, no Enter):
#   1-9     tighten cable 1 … 9
#   q w e r t y u i o   loosen cable 1 … 9 (same order as top row)
#   z       reset all cables to 0
#   + / -   stiffness up / down
#   ESC     quit
#
# tdcr_cmd.json:  { "c": [c1..c9], "young": 600, "reset": false }

import json
import os
import sys

CMD_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tdcr_cmd.json")

YOUNG_DEFAULT = 600.0
YOUNG_MIN = 50.0
YOUNG_MAX = 50000.0
MAX_PULL = 25.0
KEY_STEP = 1.0

NUM_CABLES = 9

# digit 1..9 -> index 0..8
DIGIT_INC = {str(i): i - 1 for i in range(1, 10)}
# qwerty row -> index 0..8
KEY_DEC = {"q": 0, "w": 1, "e": 2, "r": 3, "t": 4, "y": 5, "u": 6, "i": 7, "o": 8}


def _pad_c(c):
    if not isinstance(c, list):
        return [0.0] * NUM_CABLES
    out = [float(x) for x in c[:NUM_CABLES]]
    while len(out) < NUM_CABLES:
        out.append(0.0)
    return out


def read_state():
    try:
        with open(CMD_FILE) as f:
            s = json.load(f)
        s["c"] = _pad_c(s.get("c", []))
        return s
    except Exception:
        return {"c": [0.0] * NUM_CABLES, "young": YOUNG_DEFAULT, "reset": False}


def write_state(s):
    s = dict(s)
    s["c"] = _pad_c(s.get("c", []))
    with open(CMD_FILE, "w") as f:
        json.dump(s, f)


def show(s):
    c = s["c"]
    print(
        f"  S0: {c[0]:4.1f} {c[1]:4.1f} {c[2]:4.1f}   "
        f"S1: {c[3]:4.1f} {c[4]:4.1f} {c[5]:4.1f}   "
        f"S2: {c[6]:4.1f} {c[7]:4.1f} {c[8]:4.1f} mm   |  E={s['young']:.0f} kPa"
    )


def apply_delta(idx, delta):
    s = read_state()
    c = s["c"]
    c[idx] = float(max(0.0, min(MAX_PULL, c[idx] + delta)))
    s["c"] = c
    s.setdefault("young", YOUNG_DEFAULT)
    write_state(s)
    show(s)


def apply_reset():
    s = read_state()
    s["c"] = [0.0] * NUM_CABLES
    s["reset"] = True
    s.setdefault("young", YOUNG_DEFAULT)
    write_state(s)
    print("  Reset sent (SOFA will clear cables when it reads the file).")


def stiffness(mult):
    s = read_state()
    y = float(s.get("young", YOUNG_DEFAULT)) * mult
    s["young"] = max(YOUNG_MIN, min(YOUNG_MAX, y))
    s["c"] = _pad_c(s.get("c", []))
    write_state(s)
    show(s)


def run_windows_keys():
    import msvcrt

    print("\n  9 cables: 1-9 tighten   q w e r t y u i o loosen   z reset   ESC quit\n")
    show(read_state())

    while True:
        ch = msvcrt.getch()
        if ch in (b"\x1b",):
            print("\n  Bye.")
            break
        if ch in (b"\r", b"\n"):
            continue
        if ch == b"\xe0" or ch == b"\x00":
            msvcrt.getch()
            continue

        k = ch.decode("utf-8", errors="ignore").lower()
        if not k:
            continue

        if k in DIGIT_INC:
            apply_delta(DIGIT_INC[k], +KEY_STEP)
        elif k in KEY_DEC:
            apply_delta(KEY_DEC[k], -KEY_STEP)
        elif k == "z":
            apply_reset()
        elif k == "+" or k == "=":
            stiffness(2.0)
        elif k == "-" or k == "_":
            stiffness(0.5)
        elif k == "h":
            print("  1-9 +  qwer tyuio -  z reset  +/- stiff  ESC quit")
        else:
            print(f"  Unknown: {repr(k)}  (h help)")


def run_line_input():
    print("\n" + "=" * 60)
    print("  TDCR controller — 9 cables (3 sections × 3 tendons)")
    print("  1-9 tighten   q w e r t y u i o loosen   z reset   s+/s- stiff   q! = quit")
    print(f"  max pull {MAX_PULL} mm/cable   E default {YOUNG_DEFAULT} kPa")
    print("=" * 60 + "\n")

    while True:
        try:
            cmd = input("  > ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            print("\n  Bye.")
            break
        if not cmd:
            continue
        s = read_state()
        c = s["c"]

        if cmd in ("quit", "exit"):
            print("  Bye.")
            break
        if cmd == "z":
            s["reset"] = True
            write_state(s)
            print("  Reset sent.")
            continue
        if cmd == "s+":
            stiffness(2.0)
            continue
        if cmd == "s-":
            stiffness(0.5)
            continue
        if cmd == "h" or cmd == "help":
            print("  1-9 +  qwertyuio -  z reset  s+/s-")
            continue

        if len(cmd) == 1:
            if cmd in DIGIT_INC:
                c[DIGIT_INC[cmd]] = min(c[DIGIT_INC[cmd]] + KEY_STEP, MAX_PULL)
            elif cmd in KEY_DEC:
                c[KEY_DEC[cmd]] = max(c[KEY_DEC[cmd]] - KEY_STEP, 0.0)
            else:
                print(f"  Unknown: {repr(cmd)}")
                continue
            s["c"] = c
            write_state(s)
            show(s)
        else:
            print("  Type one character per command (see h)")


def main():
    if not os.path.exists(CMD_FILE):
        write_state(
            {"c": [0.0] * NUM_CABLES, "young": YOUNG_DEFAULT, "reset": False}
        )

    use_win_keys = sys.platform == "win32" and sys.stdin.isatty()
    if use_win_keys:
        try:
            import msvcrt  # noqa: F401
        except ImportError:
            use_win_keys = False

    if use_win_keys:
        run_windows_keys()
    else:
        run_line_input()


if __name__ == "__main__":
    main()
