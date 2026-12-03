#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TURBO LEAGUE  -  2D side-view car-soccer PHYSICS SANDBOX
Python 3.10+  |  pip install pygame  |  python main.py

Freeplay: one car, one heavy ball, one empty arena. No AI, no multiplayer.
The goal of this build is physics quality: rocket-boost flight, a heavy ball,
and the ability to carry / air-dribble the ball using real contact physics
(impulses + friction), never by gluing the ball to the car.

Controls
    A / LEFT   drive left  (ground)  | rotate counter-clockwise (air)
    D / RIGHT  drive right (ground)  | rotate clockwise (air)
    W / UP     jump (hold = higher). Press again in the air = dodge / 2nd jump
    SPACE      rocket boost (hold)
    R reset car + ball   B toggle infinite boost   F1 debug   P pause
    F2 slow motion       ESC quit

Headless physics tests:   python main.py --selftest

--------------------------------------------------------------------------
ARCHITECTURE (short)
  Arena     one closed polyline (arcs + goal pockets) -> list of Segment.
            The SAME list is used for drawing, car collision, ball collision,
            shadow ray-casting and goal geometry. A spatial grid makes
            "which segments are near this point" cheap.
  Car       rigid body (pos, vel, theta, omega, facing).
            nose = facing*(cos t, sin t),  up = (sin t, -cos t).
            Two wheel circles give ground contact (+ alignment to the surface
            normal, so ramps / walls / ceiling work); hull points give hard
            collisions with full rigid-body impulses.
  Ball      disc with spin. Impulse collisions with friction against arena.
  World     fixed 60 Hz logic x 4 sub-steps (240 Hz). Per sub-step:
            car forces -> ball forces -> car/arena -> ball/arena ->
            car/ball impulse (with friction + spin) -> ball/arena again ->
            squeeze fix -> goal check.
  Renderer  procedural drawing only (no external assets).
--------------------------------------------------------------------------
TUNING GUIDE (the constants that matter most for carrying / flying)
  CAR_BALL_FRICTION    grip of the hood on the ball (higher = easier carry)
  CAR_BALL_RESTITUTION lower = ball "sticks" to the car instead of bouncing
  REST_SPEED           below this closing speed collisions are inelastic
  BALL_MASS            higher = heavier ball (hits move it less)
  BOOST_ACCEL          must be clearly > GRAVITY for flight
  AIR_ANG_DAMP         higher = car stops rotating faster (fine aim)
  AIR_ANG_ACCEL/MAX_ANG_VEL  how snappy air rotation is
  BALL_RESTITUTION     wall/floor bounciness of the ball
  BALL_MAX_SPIN        spin cap (as in Rocket League); keeps hood friction gripping the ball
--------------------------------------------------------------------------
"""
import math
import os
import random
import sys
from collections import deque

if "--selftest" in sys.argv:
    os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    os.environ.setdefault("SDL_AUDIODRIVER", "dummy")

import pygame
from pygame.math import Vector2 as V2

# =============================================================================
# CONFIG  (all units: pixels and seconds; velocities px/s, accelerations px/s^2)
# =============================================================================
SCREEN_W, SCREEN_H = 1280, 720
FPS = 144
LOGIC_DT = 1.0 / 60.0            # logic tick
SUBSTEPS = 4                     # physics sub-steps per tick -> 240 Hz
SUBSTEP_DT = LOGIC_DT / SUBSTEPS

# ---- arena ------------------------------------------------------------------
ARENA_L, ARENA_R = 105, 1175     # inner playable region (x)
ARENA_T, ARENA_B = 80, 660       # ceiling y, floor y
CORNER_R = 160                   # radius of the 4 rounded corners (ramps)
ARC_SEGMENTS = 24                # segments per quarter circle
GOAL_CENTER_Y = 400              # vertical centre of both goal openings
GOAL_OPENING_H = 190             # height of the opening
GOAL_DEPTH = 90                  # pocket depth

# ---- world ------------------------------------------------------------------
GRAVITY = 600.0
BOOST_INFINITE = False            # start with infinite boost (B toggles)

# ---- car body ----------------------------------------------------------------
CAR_MASS = 3.0
CAR_LENGTH, CAR_HEIGHT = 100.0, 36.0
CAR_INERTIA_SCALE = 1.5          # multiplies m*(L^2+H^2)/12 (calms wall spins)
WHEEL_R = 13.0
WHEEL_X = 32.0                   # wheel distance from centre along the nose axis
WHEEL_DY = CAR_HEIGHT / 2 - WHEEL_R   # wheel centre is this far BELOW the centre
HULL_R = 1.5                     # radius of hull collision points
HULL_BACK = 14.0                 # how far behind a wall a hull point may be and still be pushed out
HULL_FRICTION = 0.35
GROUND_MARGIN = 3.0              # wheel counts as "touching" within this distance
CAR_ARENA_RESTITUTION = 0.10
CAR_BOUNCE_MIN_SPEED = 250.0     # slower impacts are fully inelastic

# ---- ground driving ----------------------------------------------------------
DRIVE_ACCEL = 900.0
MAX_DRIVE_SPEED = 650.0
COAST_DECEL = 250.0
BRAKE_DECEL = 1500.0
FLIP_FACING_SPEED = 200.0        # facing may flip when speed along the nose is below this
ALIGN_RATE = 14.0                # how fast the car aligns to the surface (1/s)
STICK_FORCE = 1.3                # x gravity, pulls the car into the surface it drives on
STICK_MIN_SPEED = 200.0

# ---- jump / dodge ------------------------------------------------------------
JUMP_IMPULSE = 400.0
JUMP_HOLD_ACCEL = 800.0
JUMP_HOLD_TIME = 0.15
GROUND_LOCK = 0.05               # after a jump the ground logic is disabled this long
DODGE_WINDOW = 9999.0
DODGE_IMPULSE = 600.0
DODGE_SPIN = 15.0
DODGE_CONTROL_LOCK = 0.30        # no air control for this long after a dodge
DODGE_HIT_BONUS = 250.0
SELF_RIGHT_SPIN = 8.0

# ---- air control -------------------------------------------------------------
AIR_ANG_ACCEL = 30.0
MAX_ANG_VEL = 5.0
AIR_ANG_DAMP = 5.0
AIR_DRAG = 0.02

AUTO_LAND = True
AUTO_LAND_TORQUE = 1.0
AUTO_LAND_DAMPING = 1.0
AUTO_LAND_MAX_SPIN = 2.0

# ---- boost -------------------------------------------------------------------
BOOST_ACCEL = 1000.0             # clearly larger than GRAVITY -> flight
MAX_SPEED_NO_BOOST = 600.0
MAX_SPEED_BOOST = 1000.0
ABS_MAX_SPEED = 1500.0
TERMINAL_FALL_SPEED = 1000.0
SPEED_CAP_SOFTNESS = 40.0
BOOST_DRAIN = 33.0               # per second (finite mode)
BOOST_REGEN = 15.0

# ---- ball --------------------------------------------------------------------
BALL_MASS = 0.5
BALL_RADIUS = 50.0
BALL_MAX_SPEED = 1000.0
BALL_RESTITUTION = 0.85
BALL_AIR_DRAG = 0.05
BALL_SPIN_DRAG = 0.15
BALL_MAX_SPIN = 6.0              # rad/s cap (like Rocket League): keeps contact friction "sliding" -> grip
BALL_GROUND_FRICTION = 0.20
BALL_ROLL_RESIST = 50.0
REST_SPEED = 120.0

# ---- car <-> ball ------------------------------------------------------------
CAR_BALL_RESTITUTION = 0.60
CAR_BALL_FRICTION = 1         # strong grip: lets the ball ride on the hood
GOAL_RESET_TIME = 1.0

# ---- colours -----------------------------------------------------------------
CYAN = (0, 220, 255)
ORANGE = (255, 140, 20)


# =============================================================================
# helpers
# =============================================================================
def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def approach(v, target, delta):
    if v < target:
        return min(v + delta, target)
    return max(v - delta, target)


def wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def build_hull_points():
    """Points on the car outline (local x along nose, y along up)."""
    hx, hy, clear = CAR_LENGTH / 2, CAR_HEIGHT / 2, 6.0
    pts = []
    x = -hx
    while x <= hx + 1e-6:                      # roof, every 12.5 px
        pts.append((x, hy))
        x += 12.5
    for yy in (8.0, -2.0, -(hy - clear)):      # nose and tail faces
        pts.append((hx, yy))
        pts.append((-hx, yy))
    for x in (-25.0, 0.0, 25.0):               # underside (raised above wheel bottoms)
        pts.append((x, -(hy - clear)))
    return pts


HULL_POINTS = build_hull_points()


class Input:
    __slots__ = ("left", "right", "jump_held", "jump_pressed", "boost")

    def __init__(self):
        self.left = self.right = self.jump_held = self.jump_pressed = self.boost = False


# =============================================================================
# ARENA  (single source of truth: one polyline of segments)
# =============================================================================
class Segment:
    __slots__ = ("x0", "y0", "x1", "y1", "dx", "dy", "nx", "ny", "length", "tag",
                 "minx", "maxx", "miny", "maxy")

    def __init__(self, x0, y0, x1, y1, tag):
        self.x0, self.y0, self.x1, self.y1 = x0, y0, x1, y1
        self.length = math.hypot(x1 - x0, y1 - y0)
        self.dx = (x1 - x0) / self.length
        self.dy = (y1 - y0) / self.length
        # polyline runs clockwise on screen -> inward normal is (-dy, dx)
        self.nx, self.ny = -self.dy, self.dx
        self.tag = tag
        self.minx, self.maxx = min(x0, x1), max(x0, x1)
        self.miny, self.maxy = min(y0, y1), max(y0, y1)


class Arena:
    CELL = 64
    MARGIN = 56

    def __init__(self):
        self.L, self.R, self.T, self.B = ARENA_L, ARENA_R, ARENA_T, ARENA_B
        self.goal_top = GOAL_CENTER_Y - GOAL_OPENING_H / 2.0
        self.goal_bot = GOAL_CENTER_Y + GOAL_OPENING_H / 2.0
        assert self.T + CORNER_R <= self.goal_top and self.goal_bot <= self.B - CORNER_R, \
            "goal opening must fit on the straight part of the side walls"
        verts = self._build_vertices()
        self.points = [(x, y) for x, y, _ in verts]
        self.segments = []
        n = len(verts)
        for i in range(n):
            x0, y0, tag = verts[i]
            x1, y1, _ = verts[(i + 1) % n]
            if math.hypot(x1 - x0, y1 - y0) > 1e-6:
                self.segments.append(Segment(x0, y0, x1, y1, tag))
        self.floor_segments = [s for s in self.segments if s.ny < -0.05 and abs(s.dx) > 1e-6]
        self._build_grid()

    @staticmethod
    def _arc(cx, cy, a0, a1, tag, out_tag):
        pts = []
        for i in range(ARC_SEGMENTS + 1):
            a = a0 + (a1 - a0) * i / ARC_SEGMENTS
            pts.append((cx + CORNER_R * math.cos(a), cy + CORNER_R * math.sin(a),
                        tag if i < ARC_SEGMENTS else out_tag))
        return pts

    def _build_vertices(self):
        L, R, T, B, D = self.L, self.R, self.T, self.B, GOAL_DEPTH
        gt, gb = self.goal_top, self.goal_bot
        pi = math.pi
        v = []
        v += self._arc(R - CORNER_R, T + CORNER_R, -pi / 2, 0.0, "ceil", "wallR")
        v += [(R, gt, "goalR"), (R + D, gt, "goalR"), (R + D, gb, "goalR"), (R, gb, "wallR")]
        v += self._arc(R - CORNER_R, B - CORNER_R, 0.0, pi / 2, "floor", "floor")
        v += self._arc(L + CORNER_R, B - CORNER_R, pi / 2, pi, "floor", "wallL")
        v += [(L, gb, "goalL"), (L - D, gb, "goalL"), (L - D, gt, "goalL"), (L, gt, "wallL")]
        v += self._arc(L + CORNER_R, T + CORNER_R, pi, 1.5 * pi, "ceil", "ceil")
        return v

    def _build_grid(self):
        self.grid = {}
        C, M = self.CELL, self.MARGIN
        for s in self.segments:
            for cx in range(int((s.minx - M) // C), int((s.maxx + M) // C) + 1):
                for cy in range(int((s.miny - M) // C), int((s.maxy + M) // C) + 1):
                    self.grid.setdefault((cx, cy), []).append(s)

    def contacts(self, x, y, r, margin=0.0, back=None):
        """Contacts of a circle (x, y, r) with the arena.
        Returns list of (nx, ny, depth, contact_x, contact_y); normal points INTO the arena
        (towards the circle). `margin` also reports near-touching contacts (depth > -margin)."""
        segs = self.grid.get((int(x // self.CELL), int(y // self.CELL)))
        if not segs:
            return []
        out = []
        lim = r + margin
        low = -(r if back is None else back)
        for s in segs:
            ex = x - s.x0
            ey = y - s.y0
            t = ex * s.dx + ey * s.dy
            if 0.0 < t < s.length:
                sd = ex * s.nx + ey * s.ny
                if low < sd < lim:
                    out.append((s.nx, s.ny, r - sd, x - s.nx * sd, y - s.ny * sd))
            else:
                if t <= 0.0:
                    cx, cy = s.x0, s.y0
                else:
                    cx, cy = s.x1, s.y1
                ddx = x - cx
                ddy = y - cy
                d2 = ddx * ddx + ddy * ddy
                if d2 < lim * lim:
                    d = math.sqrt(d2)
                    if d > 1e-9:
                        out.append((ddx / d, ddy / d, r - d, cx, cy))
                    else:
                        out.append((s.nx, s.ny, r, cx, cy))
        return out

    def inside(self, x, y):
        """Point-in-polygon (ray casting) on the shared polyline."""
        pts = self.points
        n = len(pts)
        inside = False
        j = n - 1
        for i in range(n):
            xi, yi = pts[i]
            xj, yj = pts[j]
            if (yi > y) != (yj > y):
                if x < (xj - xi) * (y - yi) / (yj - yi) + xi:
                    inside = not inside
            j = i
        return inside

    def ground_below(self, x, y):
        """y of the nearest up-facing surface under (x, y) (for shadows)."""
        best = None
        for s in self.floor_segments:
            if s.minx <= x <= s.maxx:
                t = (x - s.x0) / (s.x1 - s.x0)
                yy = s.y0 + t * (s.y1 - s.y0)
                if yy >= y - 2.0 and (best is None or yy < best):
                    best = yy
        return best


# =============================================================================
# CAR
# =============================================================================
class Car:
    HX = CAR_LENGTH / 2.0
    HY = CAR_HEIGHT / 2.0

    def __init__(self):
        self.mass = CAR_MASS
        self.inertia = CAR_MASS * (CAR_LENGTH ** 2 + CAR_HEIGHT ** 2) / 12.0 * CAR_INERTIA_SCALE
        self.infinite_boost = BOOST_INFINITE
        self.reset()

    def reset(self, x=330.0):
        self.pos = V2(x, ARENA_B - (WHEEL_DY + WHEEL_R))   # wheel bottoms rest on the floor
        self.vel = V2(0.0, 0.0)
        self.theta = 0.0
        self.omega = 0.0
        self.facing = 1
        self.grounded = True
        self.ground_n = V2(0.0, -1.0)
        self.roof_contact = False
        self.ground_lock = 0.0
        self.jump_hold_left = 0.0
        self.jump_dir = V2(0.0, -1.0)
        self.air_time = 0.0
        self.air_jump_ok = True
        self.dodge_lock = 0.0
        self.dodge_dir = 0
        self.since_dodge = 99.0
        self.dodge_hit_done = True
        self.intent = 0
        self.last_dir = 0
        self.boost_meter = 100.0
        self.boosting = False
        self.wheel_angle = 0.0

    # --- orientation (exact formulas from the design) -------------------------
    def nose(self):
        return V2(self.facing * math.cos(self.theta), self.facing * math.sin(self.theta))

    def up(self):
        return V2(math.sin(self.theta), -math.cos(self.theta))

    def local_to_world(self, lx, ly):
        c, s = math.cos(self.theta), math.sin(self.theta)
        nx, ny = self.facing * c, self.facing * s
        ux, uy = s, -c
        return V2(self.pos.x + nx * lx + ux * ly, self.pos.y + ny * lx + uy * ly)

    def wheel_centers(self):
        return [self.local_to_world(-WHEEL_X, -WHEEL_DY), self.local_to_world(WHEEL_X, -WHEEL_DY)]

    # --- controls + forces + integration --------------------------------------
    def _intent_from_input(self, d, n):
        """Which way should the nose point when the player presses a direction key?"""
        if abs(n.y) >= 0.5:                 # floor / ceiling-like: use SCREEN direction
            tx = -n.y                       # x component of the tangent (-n.y, n.x)
            if abs(tx) < 1e-3:
                return d
            return 1 if d * tx > 0 else -1
        return d                            # walls: D = counter-clockwise around the arena

    def step(self, dt, inp, jump_press):
        self.since_dodge += dt
        if self.ground_lock > 0.0:
            self.ground_lock -= dt
        g = self.grounded and self.ground_lock <= 0.0
        nose = self.nose()
        up = self.up()
        d_in = int(inp.right) - int(inp.left)
        acc = V2(0.0, GRAVITY)

        if g:
            self.air_time = 0.0
            self.air_jump_ok = True
        else:
            self.air_time += dt

        # ---- jump / second jump / dodge / self-right
        if jump_press:
            if g:
                self.vel += up * JUMP_IMPULSE
                self.jump_dir = V2(up)
                self.jump_hold_left = JUMP_HOLD_TIME
                self.ground_lock = GROUND_LOCK
                self.air_jump_ok = True
                self.air_time = 0.0
                g = False
            elif self.roof_contact and not self.grounded:
                self.omega = SELF_RIGHT_SPIN * (d_in if d_in != 0 else 1)
                self.vel.y -= 260.0
                self.dodge_lock = 0.35
            elif self.air_jump_ok:
                self.air_jump_ok = False
                if d_in != 0:
                    self.vel.x += d_in * DODGE_IMPULSE
                    self.omega = d_in * DODGE_SPIN
                    self.dodge_lock = DODGE_CONTROL_LOCK
                    self.dodge_dir = d_in
                    self.since_dodge = 0.0
                    self.dodge_hit_done = False
                    if self.vel.y > 0.0:
                        self.vel.y *= 0.4
                else:
                    self.vel += up * (JUMP_IMPULSE * 0.8)

        if self.jump_hold_left > 0.0:
            if inp.jump_held:
                acc += self.jump_dir * JUMP_HOLD_ACCEL
                self.jump_hold_left -= dt
            else:
                self.jump_hold_left = 0.0

        boosting = bool(inp.boost) and (self.infinite_boost or self.boost_meter > 0.0)
        self.boosting = boosting

        if g:
            # ---------- on a surface: drive along it, stick to it, align to it
            n = self.ground_n
            if d_in == 0:
                self.intent = 0
            elif d_in != self.last_dir:
                self.intent = self._intent_from_input(d_in, n)
            self.last_dir = d_in

            v_t = self.vel.dot(nose)
            if self.intent == 0:
                new = approach(v_t, 0.0, COAST_DECEL * dt)
                self.vel += nose * (new - v_t)
            elif self.intent == self.facing:
                if v_t < MAX_DRIVE_SPEED:
                    acc += nose * DRIVE_ACCEL
                elif not boosting:
                    new = approach(v_t, MAX_DRIVE_SPEED, COAST_DECEL * dt)
                    self.vel += nose * (new - v_t)
            else:
                if v_t > FLIP_FACING_SPEED:           # heavy: brake first
                    new = approach(v_t, 0.0, BRAKE_DECEL * dt)
                    self.vel += nose * (new - v_t)
                else:                                  # then mirror the car (no rotation!)
                    self.facing = self.intent
                    nose = self.nose()
            if self.intent != 0 or boosting or abs(v_t) > STICK_MIN_SPEED:
                acc -= n * (STICK_FORCE * GRAVITY)

            target = math.atan2(n.x, -n.y)             # up == n  <=>  theta = atan2(nx, -ny)
            diff = wrap_angle(target - self.theta)
            self.theta += diff * (1.0 - math.exp(-ALIGN_RATE * dt))
            self.omega = 0.0
        else:
            # ---------- airborne: rotate with A / D
            self.last_dir = 0
            if self.dodge_lock > 0.0:
                self.dodge_lock -= dt
            else:
                if d_in != 0:
                    new = self.omega + d_in * AIR_ANG_ACCEL * dt
                    if abs(new) <= MAX_ANG_VEL or abs(new) < abs(self.omega):
                        self.omega = new
                else:
                    self.omega *= math.exp(-AIR_ANG_DAMP * dt)
                if abs(self.omega) > MAX_ANG_VEL:
                    self.omega = approach(self.omega, math.copysign(MAX_ANG_VEL, self.omega), 25.0 * dt)

        # ---------- rocket boost: acceleration ALONG the nose
        if boosting:
            acc += nose * BOOST_ACCEL
            if not self.infinite_boost:
                self.boost_meter = max(0.0, self.boost_meter - BOOST_DRAIN * dt)
        elif not self.infinite_boost:
            self.boost_meter = min(100.0, self.boost_meter + BOOST_REGEN * dt)

        # ---------- integrate
        self.vel += acc * dt
        sp = self.vel.length()
        if sp > 1e-6:
            if boosting and sp > MAX_SPEED_BOOST:
                excess = sp - MAX_SPEED_BOOST
                self.vel *= (sp - excess * min(1.0, SPEED_CAP_SOFTNESS * dt)) / sp
            elif (not boosting) and (not g) and sp > MAX_SPEED_NO_BOOST:
                excess = sp - MAX_SPEED_NO_BOOST
                self.vel *= (sp - excess * min(1.0, 0.8 * dt)) / sp
            sp = self.vel.length()
            if sp > ABS_MAX_SPEED:
                self.vel *= ABS_MAX_SPEED / sp
        if not g:
            self.vel *= (1.0 - AIR_DRAG * dt)
        if self.vel.y > TERMINAL_FALL_SPEED:
            self.vel.y = TERMINAL_FALL_SPEED
        self.pos += self.vel * dt
        self.theta = wrap_angle(self.theta + self.omega * dt)
        self.wheel_angle = (self.wheel_angle + self.vel.dot(nose) / WHEEL_R * dt) % (2 * math.pi)

    # --- collision with the arena ---------------------------------------------
    def _resolve_wheel(self, arena, sgn, dbg):
        w = self.local_to_world(sgn * WHEEL_X, -WHEEL_DY)
        mx = my = 0.0
        for (nx, ny, depth, cx, cy) in arena.contacts(w.x, w.y, WHEEL_R):
            rem = depth - (mx * nx + my * ny)
            if rem > 0.0:
                self.pos.x += nx * rem
                self.pos.y += ny * rem
                mx += nx * rem
                my += ny * rem
            vn = self.vel.x * nx + self.vel.y * ny
            if vn < 0.0:
                e = CAR_ARENA_RESTITUTION if vn < -CAR_BOUNCE_MIN_SPEED else 0.0
                k = -(1.0 + e) * vn
                self.vel.x += nx * k          # rolling wheel: no tangential friction
                self.vel.y += ny * k
            if dbg is not None:
                dbg.append((cx, cy, nx, ny))

    def _resolve_hull(self, arena, dbg):
        c, s = math.cos(self.theta), math.sin(self.theta)
        nsx, nsy = self.facing * c, self.facing * s
        ux, uy = s, -c
        m, inv_i = self.mass, 1.0 / self.inertia
        for (lx, ly) in HULL_POINTS:
            rx = nsx * lx + ux * ly
            ry = nsy * lx + uy * ly
            px = self.pos.x + rx
            py = self.pos.y + ry
            mx = my = 0.0
            for (nx, ny, depth, cx, cy) in arena.contacts(px, py, HULL_R, 0.0, HULL_BACK):
                rem = depth - (mx * nx + my * ny)
                if rem > 0.0:
                    self.pos.x += nx * rem
                    self.pos.y += ny * rem
                    mx += nx * rem
                    my += ny * rem
                if ly > 0.0 and ny < -0.5 and uy > 0.3:
                    self.roof_contact = True
                vpx = self.vel.x - ry * self.omega
                vpy = self.vel.y + rx * self.omega
                vn = vpx * nx + vpy * ny
                if vn < 0.0:
                    e = CAR_ARENA_RESTITUTION if vn < -CAR_BOUNCE_MIN_SPEED else 0.0
                    rn = rx * ny - ry * nx
                    j = -(1.0 + e) * vn / (1.0 / m + rn * rn * inv_i)
                    self.vel.x += nx * j / m
                    self.vel.y += ny * j / m
                    self.omega += rn * j * inv_i
                    # friction (hull scrapes; wheels roll freely)
                    vpx = self.vel.x - ry * self.omega
                    vpy = self.vel.y + rx * self.omega
                    tx, ty = -ny, nx
                    vt = vpx * tx + vpy * ty
                    rt = rx * ty - ry * tx
                    jt = -vt / (1.0 / m + rt * rt * inv_i)
                    lim = HULL_FRICTION * j
                    jt = clamp(jt, -lim, lim)
                    self.vel.x += tx * jt / m
                    self.vel.y += ty * jt / m
                    self.omega += rt * jt * inv_i
                if dbg is not None:
                    dbg.append((cx, cy, nx, ny))

    def collide_arena(self, arena, dbg=None):
        self.roof_contact = False
        for _ in range(2):
            self._resolve_wheel(arena, -1.0, dbg)
            self._resolve_wheel(arena, 1.0, dbg)
            self._resolve_hull(arena, dbg)
        # ---- ground detection (wheels touching, surface facing the roof direction)
        up = self.up()
        gx = gy = 0.0
        cnt = 0
        for w in self.wheel_centers():
            for (nx, ny, depth, cx, cy) in arena.contacts(w.x, w.y, WHEEL_R, GROUND_MARGIN):
                if nx * up.x + ny * up.y > 0.05:
                    gx += nx
                    gy += ny
                    cnt += 1
        self.grounded = False
        if cnt:
            ln = math.hypot(gx, gy)
            if ln > 1e-6:
                self.grounded = True
                self.ground_n = V2(gx / ln, gy / ln)


# =============================================================================
# BALL
# =============================================================================
class Ball:
    def __init__(self):
        self.mass = BALL_MASS
        self.radius = BALL_RADIUS
        self.inertia = 0.5 * BALL_MASS * BALL_RADIUS ** 2
        self.reset()

    def reset(self, x=640.0, y=330.0):
        self.pos = V2(x, y)
        self.vel = V2(0.0, 0.0)
        self.ang = 0.0
        self.omega = 0.0
        self.touching = False

    def step(self, dt):
        self.vel.y += GRAVITY * dt
        self.vel *= (1.0 - BALL_AIR_DRAG * dt)
        self.omega *= (1.0 - BALL_SPIN_DRAG * dt)
        if self.omega > BALL_MAX_SPIN:
            self.omega = BALL_MAX_SPIN
        elif self.omega < -BALL_MAX_SPIN:
            self.omega = -BALL_MAX_SPIN
        sp = self.vel.length()
        if sp > BALL_MAX_SPEED:
            self.vel *= BALL_MAX_SPEED / sp
        self.pos += self.vel * dt
        self.ang += self.omega * dt

    def collide_arena(self, arena, dt, roll=True, dbg=None):
        R, m, inv_i = self.radius, self.mass, 1.0 / self.inertia
        mx = my = 0.0
        touching = False
        ln = (0.0, -1.0)
        for (nx, ny, depth, cx, cy) in arena.contacts(self.pos.x, self.pos.y, R):
            rem = depth - (mx * nx + my * ny)
            if rem > 0.0:
                self.pos.x += nx * rem
                self.pos.y += ny * rem
                mx += nx * rem
                my += ny * rem
            touching = True
            ln = (nx, ny)
            vn = self.vel.x * nx + self.vel.y * ny
            if vn < 0.0:
                e = BALL_RESTITUTION if -vn > REST_SPEED else 0.0
                k = -(1.0 + e) * vn
                self.vel.x += nx * k
                self.vel.y += ny * k
                jn = m * k
                tx, ty = -ny, nx
                vct = self.vel.x * tx + self.vel.y * ty - self.omega * R
                jt = -vct / (1.0 / m + R * R * inv_i)
                lim = BALL_GROUND_FRICTION * jn
                jt = clamp(jt, -lim, lim)
                self.vel.x += tx * jt / m
                self.vel.y += ty * jt / m
                self.omega -= R * jt * inv_i
            if dbg is not None:
                dbg.append((cx, cy, nx, ny))
        if touching and roll:
            tx, ty = -ln[1], ln[0]
            vt = self.vel.x * tx + self.vel.y * ty
            d = min(abs(vt), BALL_ROLL_RESIST * dt)
            sgn = 1.0 if vt > 0 else -1.0
            self.vel.x -= tx * sgn * d
            self.vel.y -= ty * sgn * d
            self.omega -= sgn * d / R
        self.touching = touching
        return touching


# =============================================================================
# PARTICLES
# =============================================================================
class Particles:
    def __init__(self):
        self.items = []     # [x, y, vx, vy, life, max_life, size, (r, g, b)]

    def clear(self):
        self.items = []

    def emit_exhaust(self, pos, direction, car_vel):
        for _ in range(4):
            sp = random.uniform(220, 460)
            jx, jy = random.uniform(-60, 60), random.uniform(-60, 60)
            life = random.uniform(0.22, 0.5)
            col = random.choice([(255, 140, 20), (255, 220, 60), (0, 220, 255), (255, 170, 40)])
            self.items.append([pos.x, pos.y,
                               direction.x * sp + car_vel.x * 0.35 + jx,
                               direction.y * sp + car_vel.y * 0.35 + jy,
                               life, life, random.uniform(4, 9), col])

    def emit_sparks(self, pos, normal, count):
        for _ in range(count):
            a = random.uniform(0, 2 * math.pi)
            sp = random.uniform(80, 320)
            life = random.uniform(0.15, 0.35)
            self.items.append([pos.x, pos.y,
                               normal.x * 120 + math.cos(a) * sp, normal.y * 120 + math.sin(a) * sp,
                               life, life, random.uniform(2, 4), (255, 250, 200)])

    def update(self, dt):
        keep = []
        for p in self.items:
            p[4] -= dt
            if p[4] <= 0:
                continue
            p[0] += p[2] * dt
            p[1] += p[3] * dt
            f = max(0.0, 1.0 - 2.5 * dt)
            p[2] *= f
            p[3] *= f
            keep.append(p)
        self.items = keep


# =============================================================================
# WORLD  (simulation, no drawing)
# =============================================================================
class World:
    def __init__(self):
        self.arena = Arena()
        self.car = Car()
        self.ball = Ball()
        self.particles = Particles()
        self.score_blue = 0
        self.score_orange = 0
        self.goal_timer = 0.0
        self.goal_text = ""
        self.goal_events = []
        self.failsafe_count = 0
        self.stuck_timer = 0.0
        self.trail = deque(maxlen=14)
        self.dbg = []
        self.last_hit = None
        self.reset()

    def reset(self):
        self.car.reset()
        self.ball.reset()
        self.goal_timer = 0.0
        self.goal_text = ""
        self.stuck_timer = 0.0
        self.trail.clear()
        self.particles.clear()

    # ------------------------------------------------------------------
    def update(self, dt, inp):
        self.dbg = []
        jp = inp.jump_pressed
        sub = dt / SUBSTEPS
        for i in range(SUBSTEPS):
            self.substep(sub, inp, jp and i == 0)
        car = self.car
        if car.boosting:
            nose = car.nose()
            tail = car.local_to_world(-CAR_LENGTH / 2.0 - 2.0, -2.0)
            self.particles.emit_exhaust(tail, -nose, car.vel)
        self.particles.update(dt)
        self.trail.append((self.ball.pos.x, self.ball.pos.y))
        self.sanity_check()
        if self.goal_timer > 0.0:
            self.goal_timer -= dt
            if self.goal_timer <= 0.0:
                self.car.reset()
                self.ball.reset()
                self.trail.clear()
                self.goal_text = ""

    def substep(self, dt, inp, jump_press):
        car, ball, arena = self.car, self.ball, self.arena
        car.step(dt, inp, jump_press)
        ball.step(dt)
        car.collide_arena(arena, self.dbg)
        ball.collide_arena(arena, dt, True, self.dbg)
        hit = self.collide_car_ball(dt)
        if hit:
            ball.collide_arena(arena, dt, False, None)
            self.fix_squeeze()
        self.anti_stuck(dt, hit)
        self.check_goal()

    # ------------------------------------------------------------------
    def _car_ball_overlap(self):
        """Closest point of the car's oriented rectangle to the ball centre.
        Returns (nx, ny, depth, px, py) with n pointing car -> ball, or None."""
        car, ball = self.car, self.ball
        c, s = math.cos(car.theta), math.sin(car.theta)
        nsx, nsy = car.facing * c, car.facing * s
        ux, uy = s, -c
        dx = ball.pos.x - car.pos.x
        dy = ball.pos.y - car.pos.y
        lx = dx * nsx + dy * nsy
        ly = dx * ux + dy * uy
        hx, hy, R = Car.HX, Car.HY, ball.radius
        cx = clamp(lx, -hx, hx)
        cy = clamp(ly, -hy, hy)
        ddx, ddy = lx - cx, ly - cy
        d2 = ddx * ddx + ddy * ddy
        if d2 >= R * R:
            return None
        if d2 > 1e-9:
            d = math.sqrt(d2)
            nlx, nly = ddx / d, ddy / d
            depth = R - d
        else:                                   # centre inside the rectangle
            px_, py_ = hx - abs(lx), hy - abs(ly)
            if px_ < py_:
                sg = 1.0 if lx >= 0 else -1.0
                nlx, nly, depth = sg, 0.0, R + px_
                cx, cy = sg * hx, ly
            else:
                sg = 1.0 if ly >= 0 else -1.0
                nlx, nly, depth = 0.0, sg, R + py_
                cx, cy = lx, sg * hy
        nx = nsx * nlx + ux * nly
        ny = nsy * nlx + uy * nly
        px = car.pos.x + nsx * cx + ux * cy
        py = car.pos.y + nsy * cx + uy * cy
        return nx, ny, depth, px, py

    def collide_car_ball(self, dt):
        ov = self._car_ball_overlap()
        if ov is None:
            self.last_hit = None
            return False
        car, ball = self.car, self.ball
        nx, ny, depth, px, py = ov
        mc, mb = car.mass, ball.mass
        ic, ib = car.inertia, ball.inertia
        rcx, rcy = px - car.pos.x, py - car.pos.y          # contact offset from car centre
        rbx, rby = px - ball.pos.x, py - ball.pos.y        # contact offset from ball centre
        # relative velocity of the contact point (ball minus car), including rotation
        vcx = car.vel.x - rcy * car.omega
        vcy = car.vel.y + rcx * car.omega
        vbx = ball.vel.x - rby * ball.omega
        vby = ball.vel.y + rbx * ball.omega
        vrx, vry = vbx - vcx, vby - vcy
        vn = vrx * nx + vry * ny
        j = 0.0
        if vn < 0.0:
            e = CAR_BALL_RESTITUTION if -vn > REST_SPEED else 0.0
            rcn = rcx * ny - rcy * nx
            rbn = rbx * ny - rby * nx
            inv = 1.0 / mb + 1.0 / mc + rcn * rcn / ic + rbn * rbn / ib
            j = -(1.0 + e) * vn / inv
            ball.vel.x += nx * j / mb
            ball.vel.y += ny * j / mb
            ball.omega += rbn * j / ib
            car.vel.x -= nx * j / mc
            car.vel.y -= ny * j / mc
            car.omega -= rcn * j / ic
            # ---- Coulomb friction along the tangent
            vcx = car.vel.x - rcy * car.omega
            vcy = car.vel.y + rcx * car.omega
            vbx = ball.vel.x - rby * ball.omega
            vby = ball.vel.y + rbx * ball.omega
            tx, ty = -ny, nx
            vt = (vbx - vcx) * tx + (vby - vcy) * ty
            rct = rcx * ty - rcy * tx
            rbt = rbx * ty - rby * tx
            invt = 1.0 / mb + 1.0 / mc + rct * rct / ic + rbt * rbt / ib
            jt = clamp(-vt / invt, -CAR_BALL_FRICTION * j, CAR_BALL_FRICTION * j)
            ball.vel.x += tx * jt / mb
            ball.vel.y += ty * jt / mb
            ball.omega += rbt * jt / ib
            car.vel.x -= tx * jt / mc
            car.vel.y -= ty * jt / mc
            car.omega -= rct * jt / ic
            # ---- dodge bonus (flip hit)
            if car.since_dodge < 0.25 and not car.dodge_hit_done:
                ball.vel.x += car.dodge_dir * DODGE_HIT_BONUS
                car.dodge_hit_done = True
            if j > 60.0:
                self.particles.emit_sparks(V2(px, py), V2(nx, ny), min(10, int(j / 80.0) + 2))
        # ---- positional correction: ball takes most of it, car a small share
        corr = max(depth - 0.4, 0.0) * 0.9
        sb = mc / (mc + mb)
        ball.pos.x += nx * corr * sb
        ball.pos.y += ny * corr * sb
        car.pos.x -= nx * corr * (1.0 - sb)
        car.pos.y -= ny * corr * (1.0 - sb)
        self.last_hit = (px, py, nx, ny, j)
        self.dbg.append((px, py, nx, ny))
        return True

    def fix_squeeze(self):
        """Ball pressed between the car and the arena: push the car out too."""
        ov = self._car_ball_overlap()
        if ov is not None and ov[2] > 1.0:
            nx, ny, depth = ov[0], ov[1], ov[2]
            self.car.pos.x -= nx * (depth - 0.5)
            self.car.pos.y -= ny * (depth - 0.5)

    def anti_stuck(self, dt, hit):
        ball = self.ball
        if hit and ball.touching and ball.vel.length() < 40.0 and self.last_hit:
            self.stuck_timer += dt
            if self.stuck_timer > 1.0:
                nx, ny = self.last_hit[2], self.last_hit[3]
                ball.pos.x += nx * 3.0
                ball.pos.y += ny * 3.0
                ball.vel.x += nx * 60.0
                ball.vel.y += ny * 60.0
                self.stuck_timer = 0.6
        else:
            self.stuck_timer = max(0.0, self.stuck_timer - dt * 2.0)

    def check_goal(self):
        if self.goal_timer > 0.0:
            return
        a, b = self.arena, self.ball.pos
        if a.goal_top < b.y < a.goal_bot:
            if b.x > a.R:                 # ball in the RIGHT (cyan) goal -> Orange scores
                self.score_orange += 1
                self.goal_text = "ORANGE TEAM SCORES!"
                self.goal_events.append("orange")
                self.goal_timer = GOAL_RESET_TIME
            elif b.x < a.L:               # ball in the LEFT (orange) goal -> Blue scores
                self.score_blue += 1
                self.goal_text = "BLUE TEAM SCORES!"
                self.goal_events.append("blue")
                self.goal_timer = GOAL_RESET_TIME

    def sanity_check(self):
        if not self.arena.inside(self.ball.pos.x, self.ball.pos.y):
            self.failsafe_count += 1
            self.ball.reset()
        if not self.arena.inside(self.car.pos.x, self.car.pos.y):
            self.failsafe_count += 1
            self.car.reset()


# =============================================================================
# RENDERER
# =============================================================================
class Renderer:
    def __init__(self, screen, world):
        self.screen = screen
        self.arena = world.arena
        self.f_big = pygame.font.Font(None, 84)
        self.f_title = pygame.font.Font(None, 44)
        self.f_mid = pygame.font.Font(None, 34)
        self.f_small = pygame.font.Font(None, 24)
        self.f_tiny = pygame.font.Font(None, 20)
        self.static = self._build_static()
        self.car_sprite = self._build_car_sprite()
        self.ball_sprite = self._build_ball_sprite()
        self.fx = pygame.Surface((SCREEN_W, SCREEN_H), pygame.SRCALPHA)

    # ---------------------------------------------------------------- static scene
    def _build_static(self):
        a = self.arena
        surf = pygame.Surface((SCREEN_W, SCREEN_H))
        for y in range(SCREEN_H):
            f = y / SCREEN_H
            c = (int(8 + 10 * f), int(10 + 14 * f), int(24 + 26 * f))
            pygame.draw.line(surf, c, (0, y), (SCREEN_W, y))
        blobs = pygame.Surface((SCREEN_W, SCREEN_H), pygame.SRCALPHA)
        for (bx, by, br, col) in ((200, 60, 150, (60, 120, 255)), (640, 30, 190, (80, 160, 255)),
                                  (1080, 60, 150, (255, 150, 60)), (640, 700, 260, (40, 90, 200))):
            for k in range(8, 0, -1):
                pygame.draw.circle(blobs, (col[0], col[1], col[2], 9), (bx, by), br * k // 8)
        surf.blit(blobs, (0, 0))

        pts = [(float(x), float(y)) for x, y in a.points]
        pygame.draw.polygon(surf, (28, 38, 66), pts, 16)             # outer rim
        pygame.draw.polygon(surf, (20, 96, 52), pts)                  # field
        stripes = pygame.Surface((SCREEN_W, SCREEN_H), pygame.SRCALPHA)
        for i, x in enumerate(range(0, SCREEN_W, 60)):
            if i % 2 == 0:
                pygame.draw.rect(stripes, (0, 30, 10, 55), (x, 0, 60, SCREEN_H))
        mask = pygame.Surface((SCREEN_W, SCREEN_H), pygame.SRCALPHA)
        pygame.draw.polygon(mask, (255, 255, 255, 255), pts)
        stripes.blit(mask, (0, 0), special_flags=pygame.BLEND_RGBA_MULT)
        surf.blit(stripes, (0, 0))

        # midfield markings
        cy = (a.T + a.B) // 2
        mid = (a.L + a.R) // 2
        pygame.draw.line(surf, (200, 255, 215), (mid, a.T + 10), (mid, a.B - 10), 2)
        pygame.draw.circle(surf, (200, 255, 215), (mid, cy), 90, 2)
        pygame.draw.circle(surf, (200, 255, 215), (mid, cy), 5)

        # goals: dark interior + net + team coloured frame
        gt, gb, D = int(a.goal_top), int(a.goal_bot), GOAL_DEPTH
        for (x0, col, tag) in ((a.R, CYAN, "goalR"), (a.L - D, ORANGE, "goalL")):
            pygame.draw.rect(surf, (10, 14, 26), (x0, gt, D, gb - gt))
            for xx in range(x0, x0 + D + 1, 12):
                pygame.draw.line(surf, (col[0] // 3, col[1] // 3, col[2] // 3), (xx, gt), (xx, gb), 1)
            for yy in range(gt, gb + 1, 12):
                pygame.draw.line(surf, (col[0] // 3, col[1] // 3, col[2] // 3), (x0, yy), (x0 + D, yy), 1)
        # boundary lines from the SAME segment list that physics uses
        colors = {"ceil": (0, 215, 255), "floor": (190, 255, 215), "wallL": (60, 140, 190),
                  "wallR": (60, 140, 190), "goalL": ORANGE, "goalR": CYAN}
        widths = {"ceil": 4, "floor": 5, "wallL": 3, "wallR": 3, "goalL": 5, "goalR": 5}
        for s in a.segments:
            col = colors.get(s.tag, (255, 255, 255))
            w = widths.get(s.tag, 3)
            pygame.draw.line(surf, col, (s.x0, s.y0), (s.x1, s.y1), w)
            pygame.draw.circle(surf, col, (int(s.x0), int(s.y0)), max(1, w // 2))
        return surf.convert()

    # ---------------------------------------------------------------- sprites
    def _build_car_sprite(self):
        W, H = 150, 90
        cx, cy = W // 2, H // 2
        spr = pygame.Surface((W, H), pygame.SRCALPHA)

        def P(points):
            return [(cx + x, cy + y) for x, y in points]

        pygame.draw.ellipse(spr, (0, 200, 255, 38), (4, 8, 142, 74))
        pygame.draw.ellipse(spr, (0, 200, 255, 38), (14, 16, 122, 58))
        body = [(-50, 8), (-47, -6), (-33, -9), (-24, -18), (10, -18), (26, -7),
                (46, -4), (51, 3), (50, 12), (-48, 12)]
        pygame.draw.polygon(spr, (0, 168, 235), P(body))
        pygame.draw.polygon(spr, (15, 50, 90), P([(-48, 6), (50, 6), (50, 12), (-48, 12)]))
        pygame.draw.polygon(spr, (0, 230, 255), P(body), 2)
        pygame.draw.line(spr, (255, 140, 20), (cx - 46, cy + 3), (cx + 48, cy + 3), 2)
        pygame.draw.polygon(spr, (18, 42, 80), P([(-20, -15), (7, -15), (21, -7), (-28, -7)]))
        pygame.draw.line(spr, (120, 190, 255), (cx - 18, cy - 14), (cx + 5, cy - 14), 1)
        pygame.draw.rect(spr, (255, 245, 170), (cx + 44, cy - 3, 6, 5))
        pygame.draw.rect(spr, (255, 70, 70), (cx - 50, cy - 2, 4, 6))
        pygame.draw.rect(spr, (10, 30, 60), (cx - 52, cy - 14, 12, 4))
        return spr.convert_alpha()

    def _build_ball_sprite(self):
        R = int(BALL_RADIUS)
        size = 2 * R
        spr = pygame.Surface((size, size), pygame.SRCALPHA)
        pygame.draw.circle(spr, (244, 246, 250), (R, R), R)

        def pent(px, py, r, rot):
            return [(px + r * math.cos(rot + k * 2 * math.pi / 5), py + r * math.sin(rot + k * 2 * math.pi / 5))
                    for k in range(5)]

        dark = (30, 34, 48)
        pygame.draw.polygon(spr, dark, pent(R, R, R * 0.30, -math.pi / 2))
        for k in range(5):
            a = k * 2 * math.pi / 5 - math.pi / 2
            px, py = R + R * 0.76 * math.cos(a), R + R * 0.76 * math.sin(a)
            col = (0, 200, 235) if k % 2 == 0 else (255, 150, 30)
            pygame.draw.polygon(spr, col, pent(px, py, R * 0.24, a))
            ix, iy = R + R * 0.30 * math.cos(a), R + R * 0.30 * math.sin(a)
            ox, oy = R + R * 0.55 * math.cos(a), R + R * 0.55 * math.sin(a)
            pygame.draw.line(spr, dark, (ix, iy), (ox, oy), 2)
        pygame.draw.circle(spr, dark, (R, R), R, 2)
        mask = pygame.Surface((size, size), pygame.SRCALPHA)
        pygame.draw.circle(mask, (255, 255, 255, 255), (R, R), R)
        spr.blit(mask, (0, 0), special_flags=pygame.BLEND_RGBA_MULT)
        return spr.convert_alpha()

    # ---------------------------------------------------------------- helpers
    def text(self, s, font, color, x, y, align="left", shadow=True):
        if shadow:
            sh = font.render(s, True, (0, 0, 0))
            r = sh.get_rect()
            self._anchor(r, align, x + 2, y + 2)
            self.screen.blit(sh, r)
        img = font.render(s, True, color)
        r = img.get_rect()
        self._anchor(r, align, x, y)
        self.screen.blit(img, r)

    @staticmethod
    def _anchor(r, align, x, y):
        if align == "center":
            r.midtop = (x, y)
        elif align == "right":
            r.topright = (x, y)
        else:
            r.topleft = (x, y)

    def shadow(self, x, y, base_w, base_h):
        gy = self.arena.ground_below(x, y)
        if gy is None:
            return
        h = max(0.0, gy - y)
        k = clamp(1.0 - h / 520.0, 0.25, 1.0)
        w, hh = max(6, int(base_w * k)), max(3, int(base_h * k))
        s = pygame.Surface((w, hh), pygame.SRCALPHA)
        pygame.draw.ellipse(s, (0, 0, 0, int(120 * k)), (0, 0, w, hh))
        self.screen.blit(s, (int(x - w / 2), int(gy - hh / 2)))

    # ---------------------------------------------------------------- frame
    def draw(self, world, debug, paused, slow):
        scr = self.screen
        car, ball = world.car, world.ball
        scr.blit(self.static, (0, 0))

        # shadows
        self.shadow(car.pos.x, car.pos.y, 110, 14)
        self.shadow(ball.pos.x, ball.pos.y, 76, 12)

        # ball trail + glow on an alpha layer
        self.fx.fill((0, 0, 0, 0))
        n = len(world.trail)
        for i, (tx, ty) in enumerate(world.trail):
            f = (i + 1) / max(1, n)
            pygame.draw.circle(self.fx, (120, 200, 255, int(46 * f)), (int(tx), int(ty)),
                               int(BALL_RADIUS * (0.35 + 0.55 * f)))
        bx, by = int(ball.pos.x), int(ball.pos.y)
        pygame.draw.circle(self.fx, (60, 150, 255, 28), (bx, by), int(BALL_RADIUS + 26))
        pygame.draw.circle(self.fx, (90, 180, 255, 46), (bx, by), int(BALL_RADIUS + 13))
        scr.blit(self.fx, (0, 0))

        # exhaust / sparks
        for (x, y, vx, vy, life, mlife, size, col) in world.particles.items:
            f = life / mlife
            c = (int(col[0] * f), int(col[1] * f), int(col[2] * f))
            pygame.draw.circle(scr, c, (int(x), int(y)), max(1, int(size * f)))

        self.draw_car(car)

        # ball
        rot = pygame.transform.rotate(self.ball_sprite, -math.degrees(ball.ang))
        scr.blit(rot, rot.get_rect(center=(bx, by)))

        self.draw_hud(world, slow)
        if debug:
            self.draw_debug(world)
        if paused:
            self.text("PAUSED", self.f_big, (255, 255, 255), SCREEN_W // 2, 300, "center")
        pygame.display.flip()

    def draw_car(self, car):
        spr = self.car_sprite.copy()
        cx, cy = spr.get_width() // 2, spr.get_height() // 2
        for sgn in (-1, 1):
            wx, wy = cx + sgn * WHEEL_X, cy + WHEEL_DY
            pygame.draw.circle(spr, (22, 24, 30), (int(wx), int(wy)), int(WHEEL_R))
            pygame.draw.circle(spr, (150, 160, 175), (int(wx), int(wy)), int(WHEEL_R - 5))
            for k in range(3):
                a = car.wheel_angle + k * 2 * math.pi / 3
                pygame.draw.line(spr, (60, 66, 80), (wx, wy),
                                 (wx + (WHEEL_R - 6) * math.cos(a), wy + (WHEEL_R - 6) * math.sin(a)), 2)
            pygame.draw.circle(spr, (40, 44, 56), (int(wx), int(wy)), 3)
        if car.facing < 0:
            spr = pygame.transform.flip(spr, True, False)       # mirror, never rotate 180 deg
        spr = pygame.transform.rotate(spr, -math.degrees(car.theta))
        self.screen.blit(spr, spr.get_rect(center=(int(car.pos.x), int(car.pos.y))))

    # ---------------------------------------------------------------- HUD
    def draw_hud(self, world, slow):
        scr = self.screen
        car, ball = world.car, world.ball
        self.text("TURBO LEAGUE", self.f_title, (255, 255, 255), 24, 16)
        # scoreboard
        pygame.draw.rect(scr, (12, 18, 34), (SCREEN_W // 2 - 150, 12, 300, 46), border_radius=8)
        pygame.draw.rect(scr, CYAN, (SCREEN_W // 2 - 150, 12, 100, 46), 3, border_radius=8)
        pygame.draw.rect(scr, ORANGE, (SCREEN_W // 2 + 50, 12, 100, 46), 3, border_radius=8)
        self.text(str(world.score_blue), self.f_title, CYAN, SCREEN_W // 2 - 100, 22, "center")
        self.text("BLUE", self.f_tiny, (190, 200, 220), SCREEN_W // 2 - 100 + 0, 62, "center", False)
        self.text("-", self.f_title, (255, 255, 255), SCREEN_W // 2, 22, "center")
        self.text(str(world.score_orange), self.f_title, ORANGE, SCREEN_W // 2 + 100, 22, "center")
        self.text("ORANGE", self.f_tiny, (190, 200, 220), SCREEN_W // 2 + 100, 62, "center", False)
        # speeds
        self.text("CAR  %4d px/s" % car.vel.length(), self.f_small, (200, 230, 255), SCREEN_W - 24, 18, "right")
        self.text("BALL %4d px/s" % ball.vel.length(), self.f_small, (255, 230, 200), SCREEN_W - 24, 42, "right")
        # boost bar
        bw, bh = 320, 16
        x0, y0 = SCREEN_W // 2 - bw // 2, SCREEN_H - 50
        pygame.draw.rect(scr, (12, 18, 34), (x0 - 4, y0 - 4, bw + 8, bh + 8), border_radius=6)
        frac = 1.0 if car.infinite_boost else car.boost_meter / 100.0
        pygame.draw.rect(scr, (255, 200, 40), (x0, y0, int(bw * frac), bh), border_radius=4)
        pygame.draw.rect(scr, (255, 255, 255), (x0, y0, bw, bh), 1, border_radius=4)
        label = "BOOST  INFINITE" if car.infinite_boost else "BOOST  %d" % car.boost_meter
        self.text(label, self.f_tiny, (255, 255, 255), SCREEN_W // 2, y0 - 22, "center")
        # controls
        self.text("A/D drive & rotate   W jump (hold = higher, again = dodge)   SPACE boost",
                  self.f_tiny, (190, 205, 230), 24, SCREEN_H - 44, "left", False)
        self.text("R reset   B infinite boost   F1 debug   F2 slow-mo   P pause   ESC quit",
                  self.f_tiny, (190, 205, 230), 24, SCREEN_H - 24, "left", False)
        if slow:
            self.text("SLOW MOTION", self.f_small, (255, 255, 120), 24, 64)
        if world.goal_timer > 0.0 and world.goal_text:
            self.text(world.goal_text, self.f_big, (255, 230, 40), SCREEN_W // 2, 250, "center")

    # ---------------------------------------------------------------- debug overlay
    def draw_debug(self, world):
        scr = self.screen
        car, ball = world.car, world.ball
        for s in world.arena.segments:
            pygame.draw.line(scr, (255, 255, 255), (s.x0, s.y0), (s.x1, s.y1), 1)
            mx, my = (s.x0 + s.x1) / 2, (s.y0 + s.y1) / 2
            pygame.draw.line(scr, (120, 255, 120), (mx, my), (mx + s.nx * 10, my + s.ny * 10), 1)
        for w in car.wheel_centers():
            pygame.draw.circle(scr, (255, 255, 0), (int(w.x), int(w.y)), int(WHEEL_R), 1)
        for (lx, ly) in HULL_POINTS:
            p = car.local_to_world(lx, ly)
            pygame.draw.circle(scr, (255, 60, 60), (int(p.x), int(p.y)), 2)
        nose, up = car.nose(), car.up()
        c = car.pos
        pygame.draw.line(scr, (0, 255, 0), (c.x, c.y), (c.x + nose.x * 70, c.y + nose.y * 70), 3)
        pygame.draw.line(scr, (255, 0, 255), (c.x, c.y), (c.x + up.x * 50, c.y + up.y * 50), 3)
        pygame.draw.line(scr, (80, 160, 255), (c.x, c.y), (c.x + car.vel.x * 0.2, c.y + car.vel.y * 0.2), 2)
        b = ball.pos
        pygame.draw.circle(scr, (255, 255, 0), (int(b.x), int(b.y)), int(BALL_RADIUS), 1)
        pygame.draw.line(scr, (80, 160, 255), (b.x, b.y), (b.x + ball.vel.x * 0.2, b.y + ball.vel.y * 0.2), 2)
        for (px, py, nx, ny) in world.dbg:
            pygame.draw.circle(scr, (255, 140, 0), (int(px), int(py)), 3)
            pygame.draw.line(scr, (255, 140, 0), (px, py), (px + nx * 14, py + ny * 14), 1)
        info = ["grounded: %s   roof_contact: %s" % (car.grounded, car.roof_contact),
                "facing: %+d  theta: %6.1f deg  omega: %5.2f" % (car.facing, math.degrees(car.theta), car.omega),
                "air_time: %.2f  2nd jump: %s  intent: %+d" % (car.air_time, car.air_jump_ok, car.intent),
                "ball spin: %5.2f rad/s   failsafes: %d" % (ball.omega, world.failsafe_count)]
        for i, line in enumerate(info):
            self.text(line, self.f_tiny, (255, 255, 160), 24, 96 + i * 18, "left", False)


# =============================================================================
# SELF-TEST  (python main.py --selftest)
# =============================================================================
def _sim(world, seconds, inp_fn=None, on_step=None):
    inp = Input()
    steps = int(round(seconds / LOGIC_DT))
    for i in range(steps):
        t = i * LOGIC_DT
        if inp_fn:
            inp_fn(t, inp)
        world.update(LOGIC_DT, inp)
        inp.jump_pressed = False
        if on_step:
            on_step(world, t)
    return inp


def _air_car(world, x, y, theta, facing):
    c = world.car
    c.pos = V2(x, y)
    c.vel = V2(0.0, 0.0)
    c.theta, c.omega, c.facing = theta, 0.0, facing
    c.grounded = False
    c.ground_lock = 0.0
    c.air_time = 0.0
    c.air_jump_ok = True
    return c


def _far_ball(world):
    world.ball.pos = V2(1100.0, 150.0)
    world.ball.vel = V2(0.0, 0.0)


def test_boost_direction():
    ok = True
    for facing in (1, -1):
        w = World()
        _far_ball(w)
        c = _air_car(w, 640, 300, 0.0, facing)

        def f(t, i):
            i.boost = True
        _sim(w, 0.25, f)
        ok &= (c.vel.x * facing > 150.0)
    for facing, th in ((1, -math.pi / 2), (-1, math.pi / 2)):
        w = World()
        _far_ball(w)
        c = _air_car(w, 640, 400, th, facing)
        n = c.nose()
        ok &= abs(n.x) < 1e-6 and n.y < -0.99          # nose really points up
        y0 = c.pos.y

        def f(t, i):
            i.boost = True
        _sim(w, 0.5, f)
        ok &= (c.pos.y < y0 - 40.0 and c.vel.y < -150.0)
    return ok, "thrust follows the visible nose for facing=+1 and -1; vertical boost climbs"


def test_boost_45():
    w = World()
    _far_ball(w)
    c = _air_car(w, 300, 570, -math.pi / 4, 1)
    y0 = c.pos.y
    worst = [0.0]

    def f(t, i):
        i.boost = True

    def on(wd, t):
        worst[0] = max(worst[0], wd.car.pos.y - y0)
    _sim(w, 1.0, f, on)
    ok = c.pos.y < y0 - 60.0 and worst[0] < 3.0
    return ok, "45 deg boost gains altitude (dy=%.0f px) and never sinks (max sag %.1f)" % (c.pos.y - y0, worst[0])


def test_ramp():
    w = World()
    w.ball.pos = V2(640.0, 120.0)
    w.ball.vel = V2(0.0, 0.0)
    c = w.car
    c.reset(300.0)
    prev = [V2(c.vel)]
    spike = [0.0]
    miny = [999.0]
    inp = Input()
    for i in range(int(5.0 / LOGIC_DT)):
        inp.right = True
        w.update(LOGIC_DT, inp)
        d = (c.vel - prev[0]).length()
        spike[0] = max(spike[0], d)
        prev[0] = V2(c.vel)
        miny[0] = min(miny[0], c.pos.y)
        if c.pos.x > 1140:
            break
    ok = spike[0] < 150.0 and miny[0] < 590.0 and w.failsafe_count == 0
    return ok, "ramp climb: max dv per tick %.0f px/s, highest point y=%.0f, x=%.0f" % (spike[0], miny[0], c.pos.x)


def test_ball_drop():
    w = World()
    w.car.pos = V2(300.0, 642.0)
    w.ball.pos = V2(900.0, 660.0 - BALL_RADIUS - 300.0)
    ys = []

    def on(wd, t):
        ys.append(wd.ball.pos.y)
    _sim(w, 8.0, None, on)
    floor_y = 660.0 - BALL_RADIUS
    apex = []
    for i in range(1, len(ys) - 1):
        if ys[i] < ys[i - 1] and ys[i] <= ys[i + 1] and floor_y - ys[i] > 3.0:
            apex.append(floor_y - ys[i])
    dec = all(apex[k + 1] < apex[k] for k in range(len(apex) - 1))
    rest = abs(ys[-1] - floor_y) < 1.5 and w.ball.vel.length() < 8.0
    return dec and rest and len(apex) >= 1, "bounce heights %s then rests (y=%.1f)" % (
        [round(a) for a in apex], ys[-1])


def test_ball_on_roof():
    w = World()
    c = w.car
    c.reset(640.0)
    w.ball.pos = V2(640.0, c.pos.y - Car.HY - BALL_RADIUS - 1.0)
    w.ball.vel = V2(0.0, 0.0)
    _sim(w, 2.0)
    d = w.ball.pos - c.pos
    ok = abs(d.x) < 40.0 and d.y < -(Car.HY + BALL_RADIUS - 6.0)
    return ok, "ball stays on the roof (offset %.1f, %.1f)" % (d.x, d.y)


def test_random_inputs():
    rnd = random.Random(7)
    w = World()
    w.ball.vel = V2(300.0, -200.0)
    bad = [0]
    st = {"l": 0, "r": 0, "b": 0, "jh": 0}
    inp = Input()
    for k in range(int(60.0 / LOGIC_DT)):
        if k % 18 == 0:
            st["l"], st["r"] = rnd.random() < 0.4, rnd.random() < 0.4
            st["b"] = rnd.random() < 0.55
            st["jh"] = rnd.random() < 0.3
            inp.jump_pressed = rnd.random() < 0.35
        inp.left, inp.right, inp.boost, inp.jump_held = st["l"], st["r"], st["b"], st["jh"]
        w.update(LOGIC_DT, inp)
        inp.jump_pressed = False
        if not w.arena.inside(w.ball.pos.x, w.ball.pos.y) or not w.arena.inside(w.car.pos.x, w.car.pos.y):
            bad[0] += 1
    ok = bad[0] == 0 and w.failsafe_count == 0
    return ok, "60 s of random inputs: out-of-arena ticks=%d, failsafes=%d, goals=%d" % (
        bad[0], w.failsafe_count, len(w.goal_events))


def test_goal():
    w = World()
    w.car.reset(300.0)
    w.ball.pos = V2(1100.0, 400.0)
    w.ball.vel = V2(400.0, 0.0)
    _sim(w, 4.0)
    ok = len(w.goal_events) == 1 and w.goal_events[0] == "orange"
    w2 = World()
    w2.ball.pos = V2(180.0, 400.0)
    w2.ball.vel = V2(-400.0, 0.0)
    _sim(w2, 4.0)
    ok &= len(w2.goal_events) == 1 and w2.goal_events[0] == "blue"
    # a ball that hits the wall above the opening must NOT score
    w3 = World()
    w3.ball.pos = V2(1100.0, 250.0)
    w3.ball.vel = V2(500.0, 0.0)
    _sim(w3, 1.5)
    ok &= len(w3.goal_events) == 0
    return ok, "goals counted exactly once per side, wall above the opening does not score"


def test_dodge():
    w = World()
    _far_ball(w)
    c = _air_car(w, 640, 300, 0.0, 1)

    def f(t, i):
        if t < 0.01:
            i.right = True
            i.jump_pressed = True
    _sim(w, 0.05, f)
    return c.vel.x > 400.0, "dodge adds sideways impulse (vx=%.0f)" % c.vel.x


def test_facing_flip_on_ground():
    w = World()
    w.ball.pos = V2(640.0, 120.0)
    c = w.car
    c.reset(640.0)

    def f(t, i):
        i.left = True
    _sim(w, 0.6, f)
    ok = c.facing == -1 and abs(c.theta) < 0.05 and c.vel.x < -100.0
    return ok, "driving left on the floor mirrors the car (facing=%d, theta=%.3f, vx=%.0f)" % (
        c.facing, c.theta, c.vel.x)


def _carry_run(start, T=4.0):
    """A scripted 'player' flies the car so that the ball rides on the nose/hood.
    Controller: boost while the ball is ahead of the nose, pitch the car with a PD law.
    Returns how long (s) the ball stayed in the carry zone in the air."""
    L0, Bk, P0, Klx, Kly, Kd, Kp = 98.875, 0.951, -1.327, 0.045, -0.002, 1.635, 6.963
    w = World()
    c, b = w.car, w.ball
    c.reset(250.0)
    c.pos = V2(300.0, 560.0)
    c.theta = P0
    c.vel = V2(300.0, -250.0)
    c.grounded = False
    b.pos = c.local_to_world(start[0], start[1])
    b.vel = V2(c.vel)
    inp = Input()
    held = 0.0
    for k in range(int(T / LOGIC_DT)):
        rel = b.pos - c.pos
        lx, ly = rel.dot(c.nose()), rel.dot(c.up())
        inp.boost = lx > L0 + Bk * (ly - 40.0)
        want = P0 + Klx * (lx - L0) + Kly * (ly - 40.0)
        cmd = Kp * wrap_angle(want - c.theta) - Kd * c.omega
        inp.right, inp.left = cmd > 0.3, cmd < -0.3
        w.update(LOGIC_DT, inp)
        rel = b.pos - c.pos
        lx, ly = rel.dot(c.nose()), rel.dot(c.up())
        if not (20 < lx < 140 and 0 < ly < 100 and not c.grounded):
            break
        held = (k + 1) * LOGIC_DT
    return held


def test_air_carry():
    """Proof that carrying emerges from the contact physics (no glue): ball stays on the car in the air."""
    starts = [(81.0, 37.0), (78.0, 40.0), (84.0, 34.0), (80.0, 36.0), (83.0, 39.0)]
    times = [_carry_run(s) for s in starts]
    return min(times) >= 1.5, "scripted air-dribble: ball carried %.1f-%.1f s in the air (no gluing)" % (
        min(times), max(times))


def run_selftest():
    tests = [("boost direction", test_boost_direction), ("45 deg boost flight", test_boost_45),
             ("ramp climb", test_ramp), ("ball drop / rest", test_ball_drop),
             ("ball on roof", test_ball_on_roof), ("random inputs 60 s", test_random_inputs),
             ("goal detection", test_goal), ("dodge", test_dodge),
             ("facing flip (ground)", test_facing_flip_on_ground),
             ("air dribble (scripted)", test_air_carry)]
    failed = 0
    for name, fn in tests:
        try:
            ok, msg = fn()
        except Exception as ex:                       # a crash is a failure
            import traceback
            traceback.print_exc()
            ok, msg = False, "EXCEPTION %r" % (ex,)
        print("[%s] %-24s %s" % ("PASS" if ok else "FAIL", name, msg))
        failed += 0 if ok else 1
    print("\n%d/%d tests passed" % (len(tests) - failed, len(tests)))
    return failed


# =============================================================================
# MAIN
# =============================================================================
def main():
    pygame.init()
    screen = pygame.display.set_mode((SCREEN_W, SCREEN_H))
    pygame.display.set_caption("TURBO LEAGUE - physics sandbox")
    clock = pygame.time.Clock()
    world = World()
    renderer = Renderer(screen, world)
    inp = Input()
    acc = 0.0
    paused = slow = debug = False
    jump_edge = False
    running = True
    while running:
        frame = clock.tick(FPS) / 1000.0
        for e in pygame.event.get():
            if e.type == pygame.QUIT:
                running = False
            elif e.type == pygame.KEYDOWN:
                if e.key == pygame.K_ESCAPE:
                    running = False
                elif e.key == pygame.K_r:
                    world.reset()
                elif e.key == pygame.K_b:
                    world.car.infinite_boost = not world.car.infinite_boost
                elif e.key == pygame.K_F1:
                    debug = not debug
                elif e.key == pygame.K_F2:
                    slow = not slow
                elif e.key == pygame.K_p:
                    paused = not paused
                elif e.key in (pygame.K_w, pygame.K_UP):
                    jump_edge = True
        keys = pygame.key.get_pressed()
        inp.left = keys[pygame.K_a] or keys[pygame.K_LEFT]
        inp.right = keys[pygame.K_d] or keys[pygame.K_RIGHT]
        inp.jump_held = keys[pygame.K_w] or keys[pygame.K_UP]
        inp.boost = keys[pygame.K_SPACE]
        if not paused:
            acc += min(frame, 0.05) * (0.80 if slow else 1.0)
            while acc >= LOGIC_DT:
                inp.jump_pressed = jump_edge
                jump_edge = False
                world.update(LOGIC_DT, inp)
                acc -= LOGIC_DT
        renderer.draw(world, debug, paused, slow)
    pygame.quit()


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        sys.exit(1 if run_selftest() else 0)
    main()