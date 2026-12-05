#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
k1_sim_node.py — 2D kinematic 2v2 soccer simulator for the K1 demo brain
=========================================================================

Plays the role of EVERYTHING that is not the brain node:
  * the robot motion stack (parses LocoApiTopicReq RPCs: kMove 2001,
    kRotateHead 2004, kChangeMode 2000, kGetMode 2017, kVisualKick 2038,
    kRLKickBall 100011, kRLFancyKickBall 100012, kGetUp 2008, kShoot 2024,
    kResetOdometry 2031) and answers the kGetMode query on LocoApiTopicResp,
  * the robot sensors (/odometer_state, /low_state, /head_pose,
    fall_down_recovery_state),
  * the vision pipeline (/booster_vision/detection, ground truth + noise,
    gated by a camera cone driven by the simulated head angles — this
    reproduces the real close-range ball blind zone),
  * the GameController (/robocup/game_controller, legacy v12 semantics),
  * the physics world (unicycle robots, ball friction, walls, goals),
  * the three scripted agents (teammate + two opponents incl. a keeper),
  * per-robot score tracking (individual, regardless of team) + CSV export.

The REAL brain node runs unmodified in a second process with use_sim_time
(`ros2 launch brain launch.py sim:=true ...`).

Field frame: x toward the OPPONENT goal (goal line at +length/2), y to the
left, theta CCW — identical to the brain's field frame. The sim odom frame
equals the field frame (identity mapping), so the brain's localization
converges to ground truth; add --odom-yaw-drift-deg-per-min to test
localization robustness.

Run (after sourcing ROS 2 + the built demo workspace):
    python3 k1_sim_node.py --help
"""

import argparse
import csv
import json
import math
import os
import random
import sys
import time as wall_time

ROS_OK = True
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from builtin_interfaces.msg import Time as RosTime
    from geometry_msgs.msg import Pose as RosPose
    from rosgraph_msgs.msg import Clock as RosClock
    from booster_interface.msg import Odometer, LowState, MotorState, RawBytesMsg
    from booster_msgs.msg import RpcReqMsg, RpcRespMsg
    from vision_interface.msg import Detections, DetectedObject, LineSegments
    from game_controller_interface.msg import GameControlData, TeamInfo, RobotInfo
except Exception as _e:  # allows logic_check.py to import the pure-logic part
    ROS_OK = False
    _ROS_IMPORT_ERROR = _e

# The brain package (and its Kick msg) needs the Booster SDK + rerun_sdk to
# build. The sim still runs without it — it just can't mirror /kick_ball and
# aims visual kicks along the robot heading instead.
BRAIN_MSG_OK = False
if ROS_OK:
    try:
        from brain.msg import Kick
        BRAIN_MSG_OK = True
    except Exception:
        Kick = None


# ---------------------------------------------------------------------------
# Pure logic (no ROS) — imported by logic_check.py
# ---------------------------------------------------------------------------

class Field:
    # FD_KIDSIZE from src/brain/include/types.h:
    # {length, width, penaltyDist, goalWidth, circleRadius,
    #  penaltyAreaLength, penaltyAreaWidth, goalAreaLength, goalAreaWidth}
    LENGTH = 9.0
    WIDTH = 6.0
    PENALTY_DIST = 1.5
    GOAL_WIDTH = 2.6
    CIRCLE_RADIUS = 0.75
    PENALTY_AREA_LENGTH = 2.0
    PENALTY_AREA_WIDTH = 5.0
    GOAL_AREA_LENGTH = 1.0
    GOAL_AREA_WIDTH = 3.0
    GOAL_DEPTH = 0.2          # net depth behind the goal line
    BALL_RADIUS = 0.075
    ROBOT_RADIUS = 0.20
    BALL_MASS_EFFECT = 1.0

    @staticmethod
    def wrap(a):
        """Normalize angle to [-pi, pi]."""
        return math.atan2(math.sin(a), math.cos(a))


def rotate_to_robot_frame(wx, wy, rx, ry, rtheta):
    """World (field) point -> robot frame (x forward, y left, theta CCW)."""
    dx, dy = wx - rx, wy - ry
    c, s = math.cos(rtheta), math.sin(rtheta)
    return c * dx + s * dy, -s * dx + c * dy


def ball_speed_for_power(power_m, decel):
    """Kick 'power' is the desired kick RANGE in meters (Brain::pubKickMsg
    sends power = 3.0 or 6.0 = desired kick distance). With linear rolling
    friction decel [m/s^2], a ball launched at speed v travels v^2/(2*decel)."""
    return math.sqrt(2.0 * decel * max(0.1, power_m))


def keeper_gap_aim(keeper_y, goal_width, margin):
    """S5: aim at the wider gap between the keeper and a post.
    keeper_y >= 0 means the keeper stands on the +y side; shoot to -y."""
    half = goal_width / 2.0
    target = max(0.0, half - margin)
    return -target if keeper_y >= 0.0 else target


def intercept_spot(ball_x, ball_y, rival_x, rival_y, stand_off):
    """S9: point on the rival->ball line, stand_off meters from the ball,
    facing back toward the ball."""
    d = math.hypot(rival_x - ball_x, rival_y - ball_y)
    if d < 1e-6:
        return ball_x, ball_y, 0.0
    ux, uy = (rival_x - ball_x) / d, (rival_y - ball_y) / d
    px, py = ball_x + stand_off * ux, ball_y + stand_off * uy
    theta = math.atan2(ball_y - py, ball_x - px)
    return px, py, theta


def elevation_for(cam_h, obj_h, rng):
    """Camera pitch (rad, positive = looking down) needed to center an object
    of height obj_h standing at ground distance rng, camera at cam_h."""
    rng = max(0.2, rng)
    return math.atan2(max(0.05, cam_h - obj_h), rng)


def is_visible(rel_x, rel_y, head_yaw, fov_h, range_min, range_max,
               cam_h, obj_h, head_pitch, fov_v):
    """Camera cone test in the robot frame (head_yaw is the head pan relative
    to the robot heading). Mirrors the real close-range blind zone: when the
    ball is near, the camera must pitch down enough to see it."""
    rng = math.hypot(rel_x, rel_y)
    if rng < range_min or rng > range_max:
        return False
    bearing = math.atan2(rel_y, rel_x)
    if abs(Field.wrap(bearing - head_yaw)) > fov_h / 2.0:
        return False
    need = elevation_for(cam_h, obj_h, rng)
    return head_pitch >= need - fov_v / 2.0


class Agent:
    """Simulated robot (scripted or brain-driven body)."""

    def __init__(self, name, team, number, x, y, theta, is_brain=False,
                 vx_max=1.5, vy_max=1.0, vyaw_max=2.5, accel=2.0):
        self.name = name
        self.team = team              # 'blue' (our side) or 'red'
        self.number = number
        self.x, self.y, self.theta = x, y, theta
        self.vx = self.vy = self.vyaw = 0.0
        self.cmd_vx = self.cmd_vy = self.cmd_vyaw = 0.0
        self.is_brain = is_brain
        self.vx_max, self.vy_max, self.vyaw_max = vx_max, vy_max, vyaw_max
        self.accel = accel
        self.head_pitch = 0.0
        self.head_yaw = 0.0
        self.head_pitch_cmd = 0.0
        self.head_yaw_cmd = 0.0
        self.kick_ready_at = 0.0      # sim time when the next kick may fire
        self.touches = 0
        self.goals = 0

    def teleport(self, x, y, theta):
        self.x, self.y, self.theta = x, y, theta
        self.vx = self.vy = self.vyaw = 0.0
        self.cmd_vx = self.cmd_vy = self.cmd_vyaw = 0.0


class Ball:
    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.last_touch = None        # Agent or None

    def speed(self):
        return math.hypot(self.vx, self.vy)


# ---------------------------------------------------------------------------
# ROS node
# ---------------------------------------------------------------------------

API_CHANGE_MODE = 2000
API_MOVE = 2001
API_ROTATE_HEAD = 2004
API_GET_UP = 2008
API_GET_MODE = 2017
API_SHOOT = 2024
API_RESET_ODOMETRY = 2031
API_VISUAL_KICK = 2038
API_RL_KICK = 100011
API_RL_FANCY_KICK = 100012

# Booster SDK RobotMode values (docs.booster.tech, robot_shared.hpp)
MODE_SOCCER = 4

GC_INITIAL, GC_READY, GC_SET, GC_PLAY, GC_END = 0, 1, 2, 3, 4


class K1SimNode:
    """Everything except the brain, in one node."""

    # READY waiting spots (mirrors GoToReadyPosition / kickoff geometry)
    BLUE_READY = [(-Field.LENGTH / 2 + 0.6, 0.0), (-Field.CIRCLE_RADIUS, -1.5)]
    RED_READY = [(Field.LENGTH / 2 - 0.6, 0.0), (Field.CIRCLE_RADIUS, 1.5)]
    BLUE_BRAIN_READY = (-Field.CIRCLE_RADIUS, 0.0)   # rank-0 striker (S3 steal spot)

    def __init__(self, args):
        rclpy.init()
        self.node = Node("k1_sim")
        self.node.declare_parameter("use_sim_time", True)
        self.args = args
        self.rng = random.Random(args.seed)

        self.ball = Ball()
        self.time = 0.0                                # sim time [s]
        self.match_len = args.match_secs

        # --- robots: index 0 is the REAL brain's body ---
        self.robots = [
            Agent("blue1_brain", "blue", 1, self.BLUE_READY[0][0], 0.0, 0.0,
                  is_brain=not args.no_brain),
            Agent("blue2_script", "blue", 2, self.BLUE_READY[1][0], self.BLUE_READY[1][1], 0.0,
                  vx_max=0.8, vy_max=0.6, vyaw_max=1.6),
            Agent("red1_script", "red", 3, self.RED_READY[1][0], self.RED_READY[1][1], math.pi,
                  vx_max=0.9, vy_max=0.7, vyaw_max=1.8),
            Agent("red2_keeper", "red", 4, Field.LENGTH / 2 - 0.3, 0.0, math.pi,
                  vx_max=0.6, vy_max=0.8, vyaw_max=2.0),
        ]
        self.brain = self.robots[0]
        self.blue_score = 0
        self.red_score = 0

        # --- emulated motion-stack state ---
        self.brain_mode = MODE_SOCCER
        self.visual_kick_active = False
        self.last_kick_msg = None                      # (x, y, dir, power)
        self.last_kick_msg_time = -1e9
        self.kick_pending_params = None                # (world_dir, speed, robot)
        self.kick_pending_until = -1.0
        self.odom_yaw_drift = 0.0
        self.drift_rate = math.radians(args.odom_yaw_drift_deg_per_min) / 60.0

        # --- game flow ---
        self.gc_state = GC_INITIAL
        self.state_until = self.time + float(args.initial_secs)
        self.kickoff_team = 70 if not args.no_first_kickoff else 71
        self.packet_number = 0
        self.ready_deadline = None

        # --- logging ---
        self.csv_rows = []
        self.next_score_print = 10.0

        self._setup_ros()
        self._place_for_kickoff()

    # ------------------------------------------------------------------ ROS
    def _setup_ros(self):
        n = self.node
        # QoS must MATCH the demo nodes exactly:
        #  - vision publishes Detections/LineSegments with rclcpp::QoS(1) = RELIABLE
        #  - brain subscribes with default (RELIABLE) everywhere
        reliable1 = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               history=HistoryPolicy.KEEP_LAST)
        reliable10 = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                history=HistoryPolicy.KEEP_LAST)

        self.pub_clock = n.create_publisher(RosClock, "/clock", 10)
        self.pub_odom = n.create_publisher(Odometer, "/odometer_state", reliable10)
        self.pub_low = n.create_publisher(LowState, "/low_state", reliable10)
        self.pub_head = n.create_publisher(RosPose, "/head_pose", reliable10)
        self.pub_recovery = n.create_publisher(RawBytesMsg, "fall_down_recovery_state", reliable10)
        self.pub_det = n.create_publisher(Detections, "/booster_vision/detection", reliable1)
        self.pub_lines = n.create_publisher(LineSegments, "/booster_vision/line_segments", reliable1)
        self.pub_gc = n.create_publisher(GameControlData, "/robocup/game_controller", reliable10)
        self.pub_resp = n.create_publisher(RpcRespMsg, "LocoApiTopicResp", reliable10)

        n.create_subscription(RpcReqMsg, "LocoApiTopicReq", self._on_rpc, 10)
        if BRAIN_MSG_OK:
            n.create_subscription(Kick, "/kick_ball", self._on_kick_msg, 10)
        else:
            print("[SIM] brain.msg not built — /kick_ball mirroring disabled; "
                  "visual kicks aim along the robot heading")

    # ------------------------------------------------------- callbacks ----
    def _on_rpc(self, msg):
        try:
            header = json.loads(msg.header) if msg.header else {}
            api_id = int(header.get("api_id", -1))
        except Exception:
            return
        try:
            body = json.loads(msg.body) if msg.body else {}
        except Exception:
            body = {}

        r = self.brain
        if api_id == API_MOVE:
            r.cmd_vx = float(body.get("vx", r.cmd_vx))
            r.cmd_vy = float(body.get("vy", r.cmd_vy))
            r.cmd_vyaw = float(body.get("vyaw", r.cmd_vyaw))
        elif api_id == API_ROTATE_HEAD:
            r.head_pitch_cmd = float(body.get("pitch", r.head_pitch_cmd))
            r.head_yaw_cmd = float(body.get("yaw", r.head_yaw_cmd))
        elif api_id == API_CHANGE_MODE:
            mode = body.get("mode", self.brain_mode)
            if isinstance(mode, str):
                mode = {"damping": 0, "prepare": 1, "walking": 2,
                        "custom": 3, "soccer": 4}.get(mode.lower(), self.brain_mode)
            self.brain_mode = int(mode)
        elif api_id == API_GET_MODE:
            self._respond_mode(msg.uuid)
        elif api_id == API_VISUAL_KICK:
            if self.args.no_visual_kick_skill:
                self.visual_kick_active = False   # emulate the real robot's dead skill (P0-1)
            else:
                self.visual_kick_active = bool(body.get("start", False))
            if not self.visual_kick_active:
                self.kick_pending_params = None
        elif api_id in (API_RL_KICK, API_RL_FANCY_KICK):
            if body.get("cancel"):
                self.kick_pending_params = None
            elif self._ball_near(r, 0.5):
                speed = abs(float(body.get("kick_speed", 3.0)))
                self._schedule_kick(r, r.theta + float(body.get("kick_dir", 0.0)), speed)
        elif api_id == API_GET_UP:
            pass                    # falls are disabled in this sim version
        elif api_id == API_SHOOT:
            if self._ball_near(r, 0.5):
                self._schedule_kick(r, r.theta, ball_speed_for_power(6.0, self.args.ball_decel))
        elif api_id == API_RESET_ODOMETRY:
            pass                    # odom == field frame already
        # anything else: fire-and-forget, silently accepted

    def _respond_mode(self, uuid):
        resp = RpcRespMsg()
        resp.uuid = uuid
        resp.header = json.dumps({"status": 0})
        resp.body = json.dumps({"mode": self.brain_mode})
        self.pub_resp.publish(resp)

    def _on_kick_msg(self, msg):
        # Brain::pubKickMsg semantics: (x, y) = ball pos to robot,
        # dir = desired kick dir relative to the robot heading,
        # power = desired kick range in meters.
        self.last_kick_msg = (msg.x, msg.y, msg.dir, msg.power)
        self.last_kick_msg_time = self.time

    # -------------------------------------------------------- helpers -----
    def _ball_near(self, r, dist):
        return math.hypot(self.ball.x - r.x, self.ball.y - r.y) < dist

    def _ball_in_front(self, r, dist):
        fx, fy = rotate_to_robot_frame(self.ball.x, self.ball.y, r.x, r.y, r.theta)
        return math.hypot(fx, fy) < dist and abs(math.atan2(fy, fx)) < 1.2

    def ros_now(self):
        t = RosTime()
        t.sec = int(self.time)
        t.nanosec = int((self.time - int(self.time)) * 1e9)
        return t

    def _schedule_kick(self, robot, world_dir, ball_speed):
        """Queue a kick that executes after a short motion delay."""
        if self.time < robot.kick_ready_at:
            return
        robot.kick_ready_at = self.time + self.args.kick_cooldown
        self.kick_pending_until = self.time + self.args.kick_delay
        self.kick_pending_params = (world_dir, ball_speed, robot)

    def _execute_pending_kick(self):
        if self.kick_pending_params is None or self.time < self.kick_pending_until:
            return
        world_dir, speed, robot = self.kick_pending_params
        self.kick_pending_params = None
        if not self._ball_near(robot, 0.55):           # ball drifted away
            return
        self.ball.vx = math.cos(world_dir) * speed
        self.ball.vy = math.sin(world_dir) * speed
        self.ball.last_touch = robot
        robot.touches += 1

    # ----------------------------------------------------- perception -----
    def _publish_detections(self):
        r = self.brain
        msg = Detections()
        msg.header.stamp = self.ros_now()
        msg.header.frame_id = "camera"

        def add(label, color, wx, wy, obj_h, conf, rmin, rmax):
            fx, fy = rotate_to_robot_frame(wx, wy, r.x, r.y, r.theta)
            rng = math.hypot(fx, fy)
            if not is_visible(fx, fy, r.head_yaw, self.args.fov_h, rmin, rmax,
                              self.args.cam_height, obj_h, r.head_pitch, self.args.fov_v):
                return
            if self.rng.random() < self.args.dropout:
                return
            noise = max(0.02, self.args.noise * rng)
            o = DetectedObject()
            o.label = label
            o.color = color
            o.confidence = float(conf)
            o.xmin, o.ymin, o.xmax, o.ymax = 200, 200, 260, 280   # cosmetic
            o.position_projection = [
                float(fx + self.rng.gauss(0.0, noise)),
                float(fy + self.rng.gauss(0.0, noise)),
                0.0,
            ]
            msg.detected_objects.append(o)

        add("Ball", "none", self.ball.x, self.ball.y, Field.BALL_RADIUS,
            90.0, 0.15, 7.0)
        gy = self.field_goal_half_width()
        for gx in (-Field.LENGTH / 2, Field.LENGTH / 2):
            for yy in (gy, -gy):
                add("Goalpost", "none", gx, yy, 0.8, 95.0, 0.5, 9.0)
        for rob in self.robots[1:]:
            # The real vision classifies same-color robots as "Person" and
            # opposite-color robots as "Opponent" — the brain ignores Persons
            # (treat_person_as_robot=false), which matches the solo premise.
            label = "Opponent" if rob.team == "red" else "Person"
            add(label, "red" if rob.team == "red" else "blue",
                rob.x, rob.y, 0.9, 85.0, 0.3, 7.0)

        self.pub_det.publish(msg)

        lm = LineSegments()
        lm.header.stamp = self.ros_now()
        self.pub_lines.publish(lm)                     # keep the pipeline warm

    @staticmethod
    def field_goal_half_width():
        return Field.GOAL_WIDTH / 2.0

    def _publish_sensors(self):
        r = self.brain
        self.odom_yaw_drift += self.drift_rate * 0.02
        c, s = math.cos(-self.odom_yaw_drift), math.sin(-self.odom_yaw_drift)
        odom = Odometer()
        odom.x = float(c * r.x - s * r.y)
        odom.y = float(s * r.x + c * r.y)
        odom.theta = float(Field.wrap(r.theta - self.odom_yaw_drift))
        self.pub_odom.publish(odom)

        low = LowState()
        m0, m1 = MotorState(), MotorState()
        m0.q = float(r.head_yaw)
        m1.q = float(r.head_pitch)
        low.motor_state_serial = [m0, m1]
        self.pub_low.publish(low)

        pose = RosPose()
        cy, sy = math.cos(r.head_yaw / 2.0), math.sin(r.head_yaw / 2.0)
        cp, sp = math.cos(r.head_pitch / 2.0), math.sin(r.head_pitch / 2.0)
        pose.orientation.w = cy * cp
        pose.orientation.x = 0.0
        pose.orientation.y = cy * sp
        pose.orientation.z = sy * cp
        pose.position.z = 0.32
        self.pub_head.publish(pose)

        rec = RawBytesMsg()
        rec.msg = [0, 1]                               # IS_READY, recovery available
        self.pub_recovery.publish(rec)

    # -------------------------------------------------- game controller ---
    def _publish_gc(self):
        msg = GameControlData()
        msg.header = [0x52, 0x67, 0x6D, 0x65]          # "RGme"
        msg.version = 12                               # legacy HL semantics
        msg.packet_number = self.packet_number & 0xFF
        self.packet_number += 1
        msg.players_per_team = 2
        msg.game_type = 0                              # round robin
        msg.stopped = False
        msg.game_phase = 0
        msg.set_play = 0
        msg.state = self.gc_state
        msg.first_half = 1
        msg.kick_off_team = self.kickoff_team
        msg.secondary_state = 0
        msg.secondary_state_info = [0, 0, 0, 0]
        msg.drop_in_team = 0
        msg.drop_in_time = 0xFFFF
        msg.secs_remaining = int(max(0, self.match_len - self.time))
        msg.secondary_time = 0

        blue = TeamInfo()
        blue.team_number = 70
        blue.score = self.blue_score
        blue.players = [self._robot_info(r) for r in self.robots if r.team == "blue"]
        red = TeamInfo()
        red.team_number = 71
        red.score = self.red_score
        red.players = [self._robot_info(r) for r in self.robots if r.team == "red"]
        msg.teams = [blue, red]
        self.pub_gc.publish(msg)

    @staticmethod
    def _robot_info(r):
        ri = RobotInfo()
        ri.penalty = 0
        ri.goal_keeper = (r.name == "red2_keeper")
        ri.x, ri.y, ri.theta = float(r.x), float(r.y), float(r.theta)
        return ri

    # ----------------------------------------------------------- physics --
    def _step_robot(self, r, dt):
        for attr, limit, acc in (("vx", r.vx_max, r.accel),
                                 ("vy", r.vy_max, r.accel),
                                 ("vyaw", r.vyaw_max, 6.0)):
            cmd = max(-limit, min(limit, getattr(r, "cmd_" + attr)))
            cur = getattr(r, attr)
            setattr(r, attr, cur + max(-acc * dt, min(acc * dt, cmd - cur)))
        c, s = math.cos(r.theta), math.sin(r.theta)
        r.x += (c * r.vx - s * r.vy) * dt
        r.y += (s * r.vx + c * r.vy) * dt
        r.theta = Field.wrap(r.theta + r.vyaw * dt)

        # head motion (rate-limited, pitch clamped to the K1 soft limits)
        step_p = max(-3.0 * dt, min(3.0 * dt, r.head_pitch_cmd - r.head_pitch))
        r.head_pitch = max(-0.9, min(1.4, r.head_pitch + step_p))
        step_y = max(-4.0 * dt, min(4.0 * dt, r.head_yaw_cmd - r.head_yaw))
        r.head_yaw = Field.wrap(r.head_yaw + step_y)

        m = 0.3
        r.x = max(-Field.LENGTH / 2 - m, min(Field.LENGTH / 2 + m, r.x))
        r.y = max(-Field.WIDTH / 2 - m, min(Field.WIDTH / 2 + m, r.y))

    def _step_ball(self, dt):
        b = self.ball
        sp = b.speed()
        if sp > 1e-3:
            dec = min(sp, self.args.ball_decel * dt)
            b.vx -= dec * b.vx / sp
            b.vy -= dec * b.vy / sp
        b.x += b.vx * dt
        b.y += b.vy * dt

        # robot-ball interaction (push / dribble)
        for r in self.robots:
            dx, dy = b.x - r.x, b.y - r.y
            d = math.hypot(dx, dy)
            min_d = Field.ROBOT_RADIUS + Field.BALL_RADIUS
            if d < min_d and d > 1e-6:
                nx, ny = dx / d, dy / d
                b.x += nx * (min_d - d)
                b.y += ny * (min_d - d)
                body_speed = math.hypot(r.vx, r.vy)
                push = max(0.4, body_speed * 1.2)
                b.vx = b.vx * 0.4 + nx * push
                b.vy = b.vy * 0.4 + ny * push
                b.last_touch = r
                r.touches += 1

        # walls (bounce) — goal crossing is handled by _check_goal_event
        L, W = Field.LENGTH / 2, Field.WIDTH / 2
        gy = Field.GOAL_WIDTH / 2
        if b.x > L and abs(b.y) >= gy:
            b.x, b.vx = L, -abs(b.vx) * 0.5
        elif b.x < -L and abs(b.y) >= gy:
            b.x, b.vx = -L, abs(b.vx) * 0.5
        if b.y > W:
            b.y, b.vy = W, -abs(b.vy) * 0.5
        elif b.y < -W:
            b.y, b.vy = -W, abs(b.vy) * 0.5

    def _auto_visual_kick_tick(self):
        """Emulates the onboard skill: while VisualKick is active, kick when
        the ball is at the foot, aiming along the freshest /kick_ball dir."""
        if not self.visual_kick_active:
            return
        r = self.brain
        if not self._ball_in_front(r, 0.45):
            return
        if self.last_kick_msg is not None and self.time - self.last_kick_msg_time < 0.6:
            _, _, rel_dir, power = self.last_kick_msg
            world_dir = r.theta + rel_dir
            speed = ball_speed_for_power(power, self.args.ball_decel)
        else:
            world_dir = r.theta
            speed = ball_speed_for_power(6.0, self.args.ball_decel)
        self._schedule_kick(r, world_dir, speed)

    # --------------------------------------------------- scripted agents --
    def _drive_scripted(self):
        for r in self.robots:
            if r.is_brain:
                continue
            if r.team == "blue":
                self._script_field_player(r, attack_x=Field.LENGTH / 2)
            elif r.name == "red2_keeper":
                self._script_keeper(r)
            else:
                self._script_field_player(r, attack_x=-Field.LENGTH / 2)

    def _script_field_player(self, r, attack_x):
        b = self.ball
        if self.gc_state == GC_READY:
            spot = self.BLUE_READY[1] if r.team == "blue" else self.RED_READY[1]
            self._walk_to(r, spot[0], spot[1], math.pi if spot[0] > 0 else 0.0)
            return
        if self.gc_state != GC_PLAY:
            r.cmd_vx = r.cmd_vy = r.cmd_vyaw = 0.0
            return
        fx, fy = rotate_to_robot_frame(b.x, b.y, r.x, r.y, r.theta)
        rng = math.hypot(fx, fy)
        if rng > 0.35:
            bearing = math.atan2(fy, fx)
            r.cmd_vx = min(r.vx_max, rng)
            r.cmd_vy = 0.0
            r.cmd_vyaw = max(-r.vyaw_max, min(r.vyaw_max, 2.5 * Field.wrap(bearing)))
            return
        r.cmd_vx = r.cmd_vy = 0.0
        aim = math.atan2(0.0 - b.y, attack_x - b.x)
        r.cmd_vyaw = max(-r.vyaw_max, min(r.vyaw_max, 2.5 * Field.wrap(aim - r.theta)))
        if abs(Field.wrap(aim - r.theta)) < 0.3 and self.time >= r.kick_ready_at:
            r.kick_ready_at = self.time + 1.2
            speed = ball_speed_for_power(5.0, self.args.ball_decel)
            b.vx, b.vy = math.cos(aim) * speed, math.sin(aim) * speed
            b.last_touch = r
            r.touches += 1

    def _script_keeper(self, r):
        if self.gc_state == GC_READY:
            self._walk_to(r, Field.LENGTH / 2 - 0.3, 0.0, math.pi)
            return
        if self.gc_state != GC_PLAY:
            r.cmd_vx = r.cmd_vy = r.cmd_vyaw = 0.0
            return
        target_y = max(-(Field.GOAL_WIDTH / 2 - 0.3),
                       min(Field.GOAL_WIDTH / 2 - 0.3, self.ball.y * 0.6))
        r.cmd_vy = max(-r.vy_max, min(r.vy_max, 1.5 * (target_y - r.y)))
        r.cmd_vx = 0.0
        r.cmd_vyaw = max(-r.vyaw_max, min(r.vyaw_max, 2.0 * Field.wrap(math.pi - r.theta)))

    def _walk_to(self, r, tx, ty, ttheta):
        fx, fy = rotate_to_robot_frame(tx, ty, r.x, r.y, r.theta)
        rng = math.hypot(fx, fy)
        if rng > 0.2:
            r.cmd_vx = min(r.vx_max, max(0.2, rng))
            r.cmd_vy = 0.0
            r.cmd_vyaw = max(-r.vyaw_max, min(r.vyaw_max, 2.5 * Field.wrap(math.atan2(fy, fx))))
        else:
            r.cmd_vx = r.cmd_vy = 0.0
            r.cmd_vyaw = max(-r.vyaw_max, min(r.vyaw_max, 2.0 * Field.wrap(Field.wrap(ttheta - r.theta))))

    # ------------------------------------------------------ game flow -----
    def _place_for_kickoff(self):
        """Reposition scripted agents for kickoff. The brain robot is NEVER
        teleported after startup — it walks itself (that is what READY is)."""
        self.ball.x, self.ball.y, self.ball.vx, self.ball.vy = 0.0, 0.0, 0.0, 0.0
        self.ball.last_touch = None
        b_i = r_i = 0
        for r in self.robots:
            if r.is_brain and not self.args.no_brain:
                continue
            if r.team == "blue":
                spot = self.BLUE_READY[min(b_i, 1)]
                b_i += 1
            else:
                spot = self.RED_READY[min(r_i, 1)]
                r_i += 1
            if r.name == "red2_keeper":
                spot = (Field.LENGTH / 2 - 0.3, 0.0)
            r.teleport(spot[0], spot[1], 0.0 if spot[0] < 0 else math.pi)

    def _step_game_state(self):
        # READY ends early once the brain reached its ready spot
        if self.gc_state == GC_READY:
            near = math.hypot(self.brain.x - self.BLUE_BRAIN_READY[0],
                              self.brain.y - self.BLUE_BRAIN_READY[1]) < 0.6
            if near and self.time >= self.ready_deadline:
                self.state_until = self.time           # advance now
        if self.time < self.state_until:
            return
        if self.gc_state == GC_INITIAL:
            self.gc_state = GC_READY
            self.ready_deadline = self.time + 5.0      # min settle time before SET
            self.state_until = self.time + 45.0        # walk-in cap
        elif self.gc_state == GC_READY:
            self.gc_state = GC_SET
            self.state_until = self.time + 3.0
        elif self.gc_state == GC_SET:
            self.gc_state = GC_PLAY
            self.state_until = self.time + self.match_len
            self.csv_rows.append([round(self.time, 2), "play", "-", "-", self.blue_score, self.red_score])
        elif self.gc_state == GC_PLAY:
            self.gc_state = GC_END
            self.state_until = self.time + 5.0

    def _check_goal_event(self):
        L = Field.LENGTH / 2
        gy = Field.GOAL_WIDTH / 2
        if abs(self.ball.x) > L + Field.BALL_RADIUS and abs(self.ball.y) < gy:
            scorer = self.ball.last_touch
            scoring_team = "blue" if self.ball.x > 0 else "red"
            if scoring_team == "blue":
                self.blue_score += 1
            else:
                self.red_score += 1
            scorer_name = scorer.name if scorer is not None else "unknown"
            if scorer is not None:
                scorer.goals += 1
            self.csv_rows.append([round(self.time, 2), "goal", scoring_team,
                                  scorer_name, self.blue_score, self.red_score])
            print(f"[SIM t={self.time:7.1f}] GOAL for {scoring_team} "
                  f"(last touch: {scorer_name}) — blue {self.blue_score}:{self.red_score} red")
            # conceding team kicks off next
            self.kickoff_team = 70 if scoring_team == "red" else 71
            self.gc_state = GC_READY
            self.ready_deadline = self.time + 5.0
            self.state_until = self.time + 45.0
            self.ball.x, self.ball.y, self.ball.vx, self.ball.vy = 0.0, 0.0, 0.0, 0.0

    def _out_of_bounds_fixup(self):
        """Keep the ball in play: push it back inside (light-touch rules)."""
        b = self.ball
        L, W = Field.LENGTH / 2, Field.WIDTH / 2
        gy = Field.GOAL_WIDTH / 2
        moved = False
        if b.y > W or b.y < -W:
            b.y = max(-W + 0.1, min(W - 0.1, b.y))
            b.vy *= -0.3
            moved = True
        if abs(b.x) > L + Field.GOAL_DEPTH:
            b.x = max(-L + 0.1, min(L - 0.1, b.x))
            b.vx = 0.0
            moved = True
        if moved:
            self.csv_rows.append([round(self.time, 2), "out", "-", "-", self.blue_score, self.red_score])

    # --------------------------------------------------------- main loop --
    def run(self):
        step_dt = 0.02                                 # fixed physics step (sim s)
        next_det = 0.0
        next_gc = 0.0
        next_sensors = 0.0
        acc = 0.0
        last_wall = wall_time.time()

        print(f"[SIM] field 9x6 | kickoff team={self.kickoff_team} | "
              f"brain={'real' if self.brain.is_brain else 'scripted'} | "
              f"time_scale={self.args.time_scale} | match={self.match_len}s "
              f"| noise={self.args.noise} | fov_h={self.args.fov_h}")

        while rclpy.ok():
            now_wall = wall_time.time()
            wall_dt = min(0.5, now_wall - last_wall)
            last_wall = now_wall
            acc += wall_dt * self.args.time_scale
            for _ in range(4):                     # drain queued RPCs (kMove is high-rate)
                rclpy.spin_once(self.node, timeout_sec=0.0)

            steps = 0
            while acc >= step_dt and steps < 50:
                acc -= step_dt
                self.time += step_dt
                steps += 1
                self._sim_step(step_dt)

            clock = RosClock()
            clock.clock = self.ros_now()
            self.pub_clock.publish(clock)

            if self.time >= next_det:
                self._publish_detections()
                next_det = self.time + 0.05            # 20 Hz vision
            if self.time >= next_gc:
                self._publish_gc()
                next_gc = self.time + 0.5              # 2 Hz referee
            if self.time >= next_sensors:
                self._publish_sensors()
                next_sensors = self.time + 0.02        # 50 Hz

            if self.time >= self.next_score_print:
                self.next_score_print += 10.0
                self._print_score()

            if self.gc_state == GC_END and self.time >= self.state_until:
                break
            spare = (1.0 / 50.0) - (wall_time.time() - now_wall)
            if spare > 0:
                wall_time.sleep(spare)

        self._write_csv()
        self._print_score(final=True)
        self.node.destroy_node()
        rclpy.shutdown()

    def _sim_step(self, dt):
        self._step_game_state()
        if self.gc_state in (GC_INITIAL, GC_READY, GC_SET):
            if self.gc_state == GC_READY:
                self._drive_scripted()
                if not self.brain.is_brain:
                    self._script_field_player(self.brain, Field.LENGTH / 2)
            else:
                for r in self.robots:
                    r.cmd_vx = r.cmd_vy = r.cmd_vyaw = 0.0
            for r in self.robots:
                self._step_robot(r, dt)
        else:                                          # PLAY or END
            self._drive_scripted()
            self._auto_visual_kick_tick()
            for r in self.robots:
                self._step_robot(r, dt)
            if self.gc_state == GC_PLAY:
                self._execute_pending_kick()
                self._step_ball(dt)
                self._check_goal_event()
                self._out_of_bounds_fixup()
        if self.gc_state == GC_PLAY and self.time >= self.match_len:
            self.gc_state = GC_END
            self.state_until = self.time + 5.0

    def _print_score(self, final=False):
        tag = "FINAL" if final else "score"
        per_robot = ", ".join(f"{r.name}={r.goals}" for r in self.robots if r.goals > 0) or "none yet"
        touches = ", ".join(f"{r.name}={r.touches}" for r in self.robots)
        print(f"[SIM t={self.time:7.1f}] {tag}: blue {self.blue_score} : {self.red_score} red "
              f"| per-robot goals: {per_robot} | touches: {touches}")

    def _write_csv(self):
        path = self.args.out
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["sim_time", "event", "team", "robot", "blue_score", "red_score"])
            w.writerows(self.csv_rows)
        print(f"[SIM] wrote {len(self.csv_rows)} events to {path}")


def parse_args():
    p = argparse.ArgumentParser(description="K1 2v2 soccer simulator (2D)")
    p.add_argument("--time-scale", type=float, default=1.0,
                   help="sim seconds per wall second (2.0 = twice as fast)")
    p.add_argument("--match-secs", type=float, default=600.0)
    p.add_argument("--initial-secs", type=float, default=2.0)
    p.add_argument("--seed", type=int, default=7)
    p.add_argument("--noise", type=float, default=0.03,
                   help="position noise as fraction of range")
    p.add_argument("--dropout", type=float, default=0.02,
                   help="probability of dropping each detection")
    p.add_argument("--fov-h", type=float, default=1.52, help="camera h-FOV [rad]")
    p.add_argument("--fov-v", type=float, default=1.05, help="camera v-FOV [rad]")
    p.add_argument("--cam-height", type=float, default=0.90)
    p.add_argument("--ball-decel", type=float, default=1.8)
    p.add_argument("--kick-delay", type=float, default=0.15)
    p.add_argument("--kick-cooldown", type=float, default=0.8)
    p.add_argument("--odom-yaw-drift-deg-per-min", type=float, default=0.0)
    p.add_argument("--no-brain", action="store_true",
                   help="our robot is scripted too (physics/GC test mode)")
    p.add_argument("--no-visual-kick-skill", action="store_true",
                   help="sim ignores VisualKick RPCs: emulate a dead onboard skill "
                        "to exercise the brain's S10 push-kick fallback")
    p.add_argument("--no-first-kickoff", action="store_true",
                   help="opponents kick off first")
    p.add_argument("--out", default=None, help="CSV output path")
    a = p.parse_args()
    if a.out is None:
        a.out = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                             f"sim_results_{int(wall_time.time())}.csv")
    return a


def main():
    args = parse_args()
    if not ROS_OK:
        print("ROS 2 / demo message packages not importable. Source the "
              "workspaces first:\n"
              "  source /opt/ros/$ROS_DISTRO/setup.bash\n"
              "  source <demo_workspace>/install/setup.bash", file=sys.stderr)
        sys.exit(1)
    node = K1SimNode(args)
    node.run()


if __name__ == "__main__":
    main()
