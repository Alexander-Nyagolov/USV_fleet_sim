#!/usr/bin/env python3
"""Keyboard teleoperation (manual control) for the simulated USV fleet.

Sends RC overrides (RC1 steering, RC3 throttle) to the selected vehicle while it
is in a manual mode (MANUAL / ACRO / STEERING). Other vehicles keep whatever
autopilot mode they are in, so you can drive one boat by hand while the rest
run missions or GUIDED formations.

  Tab / 1-9   select vehicle            A / D   arm / disarm
  w / s, Up/Down     throttle +/- 10 %   m  MANUAL
  a / d, Left/Right  steer left / right  h  HOLD
  x           centre steering           o       LOITER
  space       stop (throttle+steer 0)   g       GUIDED
  q           quit                      u       AUTO      r  RTL

Run in a real terminal, not inside an IDE output pane.
For a joystick/gamepad use QGroundControl's joystick support instead.
"""
from __future__ import annotations

import curses
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fleet import Fleet  # noqa: E402

MANUAL_MODES = {"MANUAL", "ACRO", "STEERING"}
RATE_HZ = 10


def pct_to_pwm(pct: float) -> int:
    return int(1500 + max(-100.0, min(100.0, pct)) * 5)  # 1000..2000 = full RC range (RCx_MIN/MAX)


def run(stdscr) -> None:
    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.timeout(0)

    fleet = Fleet("teleop_port")
    stdscr.addstr(0, 0, "Connecting to fleet...")
    stdscr.refresh()
    for v in fleet.vehicles:
        v.connect(timeout=3.0)

    sel = 0
    throttle = 0.0
    steering = 0.0
    overriding = False
    last_send = 0.0
    note = ""

    while True:
        fleet.poll(0)
        veh = fleet.vehicles[sel]

        key = stdscr.getch()
        if key != -1:
            arrows = {curses.KEY_UP: "w", curses.KEY_DOWN: "s", curses.KEY_LEFT: "a", curses.KEY_RIGHT: "d"}
            ch = arrows.get(key) or (chr(key) if 0 <= key < 256 else "")
            if not ch:
                continue  # resize, function keys, ...: nothing to do
            if ch == "q":
                break
            if ch == "\t" or ch.isdigit():
                if overriding:
                    veh.release_override()
                    overriding = False
                if ch == "\t":
                    sel = (sel + 1) % len(fleet.vehicles)
                elif 1 <= int(ch) <= len(fleet.vehicles):
                    sel = int(ch) - 1
                throttle = steering = 0.0
                veh = fleet.vehicles[sel]
                note = f"selected {veh.name}"
            elif ch == "w":
                throttle += 10
            elif ch == "s":
                throttle -= 10
            elif ch == "a":
                steering -= 10
            elif ch == "d":
                steering += 10
            elif ch == "x":
                steering = 0.0
            elif ch == " ":
                throttle = steering = 0.0
            elif ch == "A":
                veh.arm()
                note = f"arm -> {veh.name}"
            elif ch == "D":
                veh.disarm()
                note = f"disarm -> {veh.name}"
            elif ch in "mhogur":
                mode = {"m": "MANUAL", "h": "HOLD", "o": "LOITER", "g": "GUIDED", "u": "AUTO", "r": "RTL"}[ch]
                if mode == "MANUAL":
                    throttle = steering = 0.0
                veh.set_mode(mode)
                note = f"{mode} -> {veh.name}"
            throttle = max(-100.0, min(100.0, throttle))
            steering = max(-100.0, min(100.0, steering))

        now = time.time()
        if now - last_send >= 1.0 / RATE_HZ:
            last_send = now
            if veh.state.mode in MANUAL_MODES:
                veh.rc_override(steering=pct_to_pwm(steering), throttle=pct_to_pwm(throttle))
                overriding = True
            elif overriding:
                veh.release_override()
                overriding = False

        # ---- draw
        stdscr.erase()
        stdscr.addstr(0, 0, "USV fleet teleop  (q quit, Tab/1-9 select, w/s throttle, a/d steer, space stop)")
        stdscr.addstr(1, 0, "A/D arm/disarm   m MANUAL  h HOLD  o LOITER  g GUIDED  u AUTO  r RTL")
        hdr = f"{'':2}{'name':<10}{'link':<6}{'armed':<7}{'mode':<10}{'x_E':>8}{'y_N':>8}{'hdg':>6}{'gs':>6}  msg"
        stdscr.addstr(3, 0, hdr)
        for i, v in enumerate(fleet.vehicles):
            s = v.state
            line = (
                f"{'>' if i == sel else ' ':2}{v.name:<10}{'ok' if s.alive else '--':<6}{'yes' if s.armed else 'no':<7}"
                f"{s.mode:<10}{s.x_east:>8.1f}{s.y_north:>8.1f}{s.heading_deg:>6.0f}{s.groundspeed:>6.2f}  {s.last_text[:40]}"
            )
            stdscr.addstr(4 + i, 0, line, curses.A_REVERSE if i == sel else 0)
        row = 5 + len(fleet.vehicles)
        state = "RC OVERRIDE ACTIVE" if overriding else "no override (switch to MANUAL with m)"
        stdscr.addstr(row, 0, f"{veh.name}: throttle {throttle:+5.0f} %   steering {steering:+5.0f} %   [{state}]")
        stdscr.addstr(row + 1, 0, note)
        stdscr.refresh()
        time.sleep(0.02)

    for v in fleet.vehicles:
        v.release_override()


if __name__ == "__main__":
    curses.wrapper(run)
