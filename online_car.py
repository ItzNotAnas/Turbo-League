# -*- coding: utf-8 -*-
"""
online_car.py - the car used in ONLINE matches (your main.py stays untouched).

It is your Car from main.py with these rule changes:
    * Controls      A/D drive + rotate | W nose up (also on the ground) | Space jump | Shift boost
    * Auto flip     only when the car lies on its back AND its roof touches a surface
    * Boost         meter is 150 (+50 %), refills ONLY while the bottom of the car touches a
                    surface (ground, ceiling, wall, ball)
Tuning constants are at the top of this file.
"""
import math

from pygame.math import Vector2 as V2

import main as tl

# ---- boost --------------------------------------------------------------------
BOOST_MAX = 150.0                    # was 100
BOOST_DRAIN = tl.BOOST_DRAIN         # per second while boosting
BOOST_REFILL = tl.BOOST_REGEN        # per second while the bottom touches a surface

# ---- W = nose up ----------------------------------------------------------------
PITCH_MAX = math.radians(80.0)       # how far the nose rises on the ground (wheelie)
PITCH_RATE = 3.5                     # rad/s
AIR_FACE_UP_GAIN = 6.0               # in the air W turns the nose to point straight up

# ---- automatic flip when on its back -------------------------------------------
AUTO_FLIP_DELAY = 0.20               # seconds lying on the roof before the flip starts
FLIP_HOP = 100.0                     # little upward kick so the car can turn over
FLIP_SPIN = 4.0                      # rad/s (slow turn = low, quick flip; faster just bounces the car up)
FLIP_MAX_TIME = 0.9


class OInput:
    __slots__ = ("left", "right", "up", "jump_held", "jump_pressed", "boost")

    def __init__(self):
        self.left = self.right = self.up = self.jump_held = self.jump_pressed = self.boost = False


class OnlineCar(tl.Car):
    def __init__(self):
        super().__init__()
        self.infinite_boost = False      # finite meter; the "infinite boost" pickup switches this on for 10 s

    def reset(self, x=330.0):
        super().reset(x)
        self.boost_meter = BOOST_MAX
        self.pitch = 0.0
        self.roof_time = 0.0
        self.righting = 0.0
        self.flip_dir = 1
        self.bottom_ball_t = 0.0         # >0 while the underside of the car touches the ball

    # wheelie: only the wheels touch the floor (the tail may dip a few px - invisible)
    def _resolve_hull(self, arena, dbg):
        if self.pitch > 0.05 and self.grounded:
            return
        super()._resolve_hull(arena, dbg)

    def _start_righting(self, d_in):
        self.righting = FLIP_MAX_TIME
        self.flip_dir = d_in if d_in != 0 else (1 if self.facing >= 0 else -1)
        self.vel.y -= FLIP_HOP
        self.roof_time = 0.0

    # --- controls + forces + integration --------------------------------------
    def step(self, dt, inp, jump_press):
        self.since_dodge += dt
        if self.bottom_ball_t > 0.0:
            self.bottom_ball_t -= dt
        if self.ground_lock > 0.0:
            self.ground_lock -= dt
        g = self.grounded and self.ground_lock <= 0.0
        nose = self.nose()
        up = self.up()
        d_in = int(inp.right) - int(inp.left)
        w_in = bool(inp.up)
        acc = V2(0.0, tl.GRAVITY)

        if g:
            self.air_time = 0.0
            self.air_jump_ok = True
            self.righting = 0.0
        else:
            self.air_time += dt

        # ---- lying on its back with the ROOF on a surface -> flip over by itself
        on_back = self.roof_contact and not self.grounded
        if on_back:
            self.roof_time += dt
            if self.roof_time >= AUTO_FLIP_DELAY and self.righting <= 0.0:
                self._start_righting(d_in)
        else:
            self.roof_time = 0.0

        # ---- jump (Space) / flip when on back / second jump / dodge
        if jump_press:
            if g:
                n = V2(self.ground_n)
                self.vel += n * tl.JUMP_IMPULSE
                self.jump_dir = V2(n)
                self.jump_hold_left = tl.JUMP_HOLD_TIME
                self.ground_lock = tl.GROUND_LOCK
                self.air_jump_ok = True
                self.air_time = 0.0
                g = False
            elif on_back:
                self._start_righting(d_in)
            elif self.air_jump_ok:
                self.air_jump_ok = False
                if d_in != 0:
                    self.vel.x += d_in * tl.DODGE_IMPULSE
                    self.omega = d_in * tl.DODGE_SPIN
                    self.dodge_lock = tl.DODGE_CONTROL_LOCK
                    self.dodge_dir = d_in
                    self.since_dodge = 0.0
                    self.dodge_hit_done = False
                    if self.vel.y > 0.0:
                        self.vel.y *= 0.4
                else:
                    self.vel += up * (tl.JUMP_IMPULSE * 0.8)

        if self.jump_hold_left > 0.0:
            if inp.jump_held:
                acc += self.jump_dir * tl.JUMP_HOLD_ACCEL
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

            tang = V2(-n.y, n.x) * self.facing           # direction along the surface (nose may be raised)
            v_t = self.vel.dot(tang)
            if self.intent == 0:
                new = tl.approach(v_t, 0.0, tl.COAST_DECEL * dt)
                self.vel += tang * (new - v_t)
            elif self.intent == self.facing:
                if v_t < tl.MAX_DRIVE_SPEED:
                    acc += tang * tl.DRIVE_ACCEL
                elif not boosting:
                    new = tl.approach(v_t, tl.MAX_DRIVE_SPEED, tl.COAST_DECEL * dt)
                    self.vel += tang * (new - v_t)
            else:
                if v_t > tl.FLIP_FACING_SPEED:             # heavy: brake first
                    new = tl.approach(v_t, 0.0, tl.BRAKE_DECEL * dt)
                    self.vel += tang * (new - v_t)
                else:                                      # then mirror the car (no rotation!)
                    self.facing = self.intent
                    tang = V2(-n.y, n.x) * self.facing

            # W = raise the nose, also on the ground (floor-like surfaces only)
            if w_in and n.y < -0.5:
                self.pitch = min(PITCH_MAX, self.pitch + PITCH_RATE * dt)
            else:
                self.pitch = max(0.0, self.pitch - PITCH_RATE * dt)

            if self.pitch < 0.1 and (self.intent != 0 or boosting or abs(v_t) > tl.STICK_MIN_SPEED):
                acc -= n * (tl.STICK_FORCE * tl.GRAVITY)

            target = math.atan2(n.x, -n.y) - self.facing * self.pitch
            diff = tl.wrap_angle(target - self.theta)
            self.theta += diff * (1.0 - math.exp(-tl.ALIGN_RATE * dt))
            self.omega = 0.0
            nose = self.nose()
        else:
            # ---------- airborne
            self.last_dir = 0
            self.pitch = 0.0
            if self.righting > 0.0:
                # automatic flip: turn the car wheels-down
                diff = tl.wrap_angle(0.0 - self.theta)
                if abs(diff) < 0.12:
                    self.righting = 0.0
                    self.omega *= 0.3
                else:
                    if abs(diff) > 2.8:
                        diff = math.copysign(math.pi, self.flip_dir)
                    self.omega = tl.clamp(diff * 10.0, -FLIP_SPIN, FLIP_SPIN)
                    self.righting -= dt
            elif self.dodge_lock > 0.0:
                self.dodge_lock -= dt
            elif w_in:
                # W: swing the nose up until it points straight up, then hold
                target = -self.facing * (math.pi / 2.0)
                diff = tl.wrap_angle(target - self.theta)
                want = tl.clamp(diff * AIR_FACE_UP_GAIN, -tl.MAX_ANG_VEL, tl.MAX_ANG_VEL)
                self.omega = tl.approach(self.omega, want, tl.AIR_ANG_ACCEL * dt)
            else:
                if d_in != 0:
                    new = self.omega + d_in * tl.AIR_ANG_ACCEL * dt
                    if abs(new) <= tl.MAX_ANG_VEL or abs(new) < abs(self.omega):
                        self.omega = new
                else:
                    self.omega *= math.exp(-tl.AIR_ANG_DAMP * dt)
                if abs(self.omega) > tl.MAX_ANG_VEL:
                    self.omega = tl.approach(self.omega, math.copysign(tl.MAX_ANG_VEL, self.omega), 25.0 * dt)

        # ---------- rocket boost (Shift): acceleration ALONG the nose
        if boosting:
            acc += nose * tl.BOOST_ACCEL
            if not self.infinite_boost:
                self.boost_meter = max(0.0, self.boost_meter - BOOST_DRAIN * dt)
        elif not self.infinite_boost and (self.grounded or self.bottom_ball_t > 0.0):
            # refill ONLY while the bottom of the car touches ground / ceiling / wall / ball
            self.boost_meter = min(BOOST_MAX, self.boost_meter + BOOST_REFILL * dt)

        # ---------- integrate
        self.vel += acc * dt
        sp = self.vel.length()
        if sp > 1e-6:
            if boosting and sp > tl.MAX_SPEED_BOOST:
                excess = sp - tl.MAX_SPEED_BOOST
                self.vel *= (sp - excess * min(1.0, tl.SPEED_CAP_SOFTNESS * dt)) / sp
            elif (not boosting) and (not g) and sp > tl.MAX_SPEED_NO_BOOST:
                excess = sp - tl.MAX_SPEED_NO_BOOST
                self.vel *= (sp - excess * min(1.0, 0.8 * dt)) / sp
            sp = self.vel.length()
            if sp > tl.ABS_MAX_SPEED:
                self.vel *= tl.ABS_MAX_SPEED / sp
        if not g:
            self.vel *= (1.0 - tl.AIR_DRAG * dt)
        if self.vel.y > tl.TERMINAL_FALL_SPEED:
            self.vel.y = tl.TERMINAL_FALL_SPEED
        self.pos += self.vel * dt
        self.theta = tl.wrap_angle(self.theta + self.omega * dt)
        self.wheel_angle = (self.wheel_angle + self.vel.dot(nose) / tl.WHEEL_R * dt) % (2 * math.pi)
