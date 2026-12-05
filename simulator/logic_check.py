#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
logic_check.py — no-ROS sanity tests for the simulator's pure math.
Run anywhere:  python3 logic_check.py
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from k1_sim_node import (Field, ball_speed_for_power, keeper_gap_aim,
                         intercept_spot, is_visible, elevation_for,
                         rotate_to_robot_frame, K1SimNode, ROS_OK)

FAILURES = []


def check(name, cond, detail=""):
    status = "ok" if cond else "FAIL"
    print(f"  [{status}] {name} {detail}")
    if not cond:
        FAILURES.append(name)


def main():
    print(f"ROS importable: {ROS_OK} (not required for these tests)\n")

    # 1. Field dimensions == FD_KIDSIZE from the demo source
    print("Field geometry (FD_KIDSIZE)")
    check("length", Field.LENGTH == 9.0)
    check("width", Field.WIDTH == 6.0)
    check("goal width", Field.GOAL_WIDTH == 2.6)
    check("circle radius", Field.CIRCLE_RADIUS == 0.75)
    check("penalty dist", Field.PENALTY_DIST == 1.5)

    # 2. Kick power -> speed -> traveled distance round trip
    print("Kick power model")
    v = ball_speed_for_power(6.0, 1.8)
    dist = v * v / (2 * 1.8)
    check("power 6.0 travels 6.0 m", abs(dist - 6.0) < 1e-9, f"v={v:.3f} m/s")
    v = ball_speed_for_power(3.0, 1.8)
    dist = v * v / (2 * 1.8)
    check("power 3.0 travels 3.0 m", abs(dist - 3.0) < 1e-9)
    # first-strike check: a 4.5 m shot (center -> goal) reaches goal from kickoff
    v45 = ball_speed_for_power(6.0, 1.8)
    check("kickoff shot range >= 4.5 m", v45 * v45 / (2 * 1.8) >= 4.5)

    # 3. Keeper-gap aiming (S5) — matches CalcKickDir replacement
    print("Keeper-gap aiming")
    check("keeper +y -> shoot -y", keeper_gap_aim(1.0, 2.6, 0.35) < 0)
    check("keeper -y -> shoot +y", keeper_gap_aim(-1.0, 2.6, 0.35) > 0)
    check("margin honored", abs(keeper_gap_aim(1.0, 2.6, 0.35)) == abs(1.3 - 0.35))
    check("keeper centered -> still inside mouth",
          abs(keeper_gap_aim(0.0, 2.6, 0.35)) < 1.3)

    # 4. Intercept spot (S9) — matches InterceptBallPath node
    print("Intercept spot")
    px, py, th = intercept_spot(0.0, 0.0, 1.0, 1.0, 0.3)
    d = math.hypot(px, py)
    check("spot is stand_off from ball", abs(d - 0.3) < 1e-9, f"({px:.3f},{py:.3f})")
    check("spot on rival->ball line", abs(py - px) < 1e-9)
    facing = math.atan2(0.0 - py, 0.0 - px)
    check("faces the ball", abs(Field.wrap(th - facing)) < 1e-9)

    # 5. Camera cone + blind zone (P0-2 emulation)
    print("Camera cone / blind zone")
    # far ball: visible even with head level
    check("far ball visible, head level",
          is_visible(5.0, 0.0, 0.0, 1.52, 0.15, 7.0, 0.9, 0.075, 0.0, 1.05))
    # near ball needs head-down; kVisionKickHeadDownPitch = 0.7
    check("0.5 m ball visible at pitch 0.7",
          is_visible(0.5, 0.0, 0.0, 1.52, 0.15, 7.0, 0.9, 0.075, 0.7, 1.05))
    check("0.5 m ball INVISIBLE at pitch 0.3",
          not is_visible(0.5, 0.0, 0.0, 1.52, 0.15, 7.0, 0.9, 0.075, 0.3, 1.05))
    # find the blind radius at pitch 0.7 (search far -> near; visibility
    # improves with range, so the largest invisible radius is the boundary)
    blind = None
    for r_cm in range(120, 15, -1):
        r = r_cm / 100.0
        if not is_visible(r, 0.0, 0.0, 1.52, 0.15, 7.0, 0.9, 0.075, 0.7, 1.05):
            blind = r
            break
    print(f"      blind zone at head pitch 0.7 starts inside r={blind} m" if blind
          else "      no blind zone at pitch 0.7")
    check("close-range blind zone exists (matches real K1 issue)", blind is not None)
    # horizontal cone
    check("outside h-FOV invisible",
          not is_visible(2.0, 2.0, 0.0, 1.52, 0.15, 7.0, 0.9, 0.075, 0.7, 1.05))
    check("inside h-FOV visible",
          is_visible(2.0, 0.5, 0.0, 1.52, 0.15, 7.0, 0.9, 0.075, 0.7, 1.05))

    # 6. Frame transforms round trip
    print("Frame transforms")
    wx, wy = rotate_to_robot_frame(3.0, -1.0, 1.0, 2.0, 0.7)
    # manual: dx=2, dy=-3 -> fx=cos(.7)*2+sin(.7)*(-3), fy=-sin(.7)*2+cos(.7)*(-3)
    fx = math.cos(0.7) * 2 + math.sin(0.7) * (-3)
    fy = -math.sin(0.7) * 2 + math.cos(0.7) * (-3)
    check("world->robot matches manual", abs(wx - fx) < 1e-12 and abs(wy - fy) < 1e-9)

    # 7. Steal spot (S3): rank-0 ready spot is 0.75 m from the ball
    print("Kickoff steal spot")
    d = math.hypot(K1SimNode.BLUE_BRAIN_READY[0], K1SimNode.BLUE_BRAIN_READY[1])
    check("brain ready spot = circle edge (0.75 m)", abs(d - 0.75) < 1e-9)
    check("ready spot in own half", K1SimNode.BLUE_BRAIN_READY[0] < 0)

    print()
    if FAILURES:
        print(f"{len(FAILURES)} FAILURES: {FAILURES}")
        return 1
    print("All logic checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
