#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TURBO LEAGUE - ONLINE 1v1 SERVER
    py -m pip install -r requirements.txt
    py server.py                    -> http://localhost:8080

Folder:  main.py (your game, unchanged) | online_car.py | server.py | static/index.html

How it works
    * The server runs the REAL physics from your main.py (Arena, Ball, collisions) plus the
      online car rules from online_car.py. Browsers only send key states and draw what they receive.
    * Matchmaking: first player who clicks Play waits, the next one is paired with them.
    * Each match: 60 Hz tick, 2 cars + 1 ball, first to WIN_SCORE goals wins.
    * Abilities: rare glowing orbs appear on the floor. Driving into one gives that ability for 10 s:
          shield   your own goal is closed (ball and cars bounce off it)
          boost    infinite boost
          slow     the ball and your opponent move in slow motion, you stay at normal speed
    * Chat is relayed only between the two players of a match. Nothing is stored anywhere.
"""
import asyncio
import json
import math
import os
import random
import sys
import time
from pathlib import Path

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

from aiohttp import web, WSMsgType
from pygame.math import Vector2 as V2

try:
    import main as tl                                   # your original game file (physics only is used)
    from online_car import OnlineCar, OInput, BOOST_MAX
except ModuleNotFoundError as e:
    sys.exit("\nCould not import %s.\n"
             "  1) server.py, online_car.py and your main.py must be in the SAME folder\n"
             "  2) install the libraries:  py -m pip install aiohttp pygame-ce\n" % e)

# =============================================================================
# SETTINGS
# =============================================================================
HOST = os.environ.get("HOST", "0.0.0.0")
PORT = int(os.environ.get("PORT", "8080"))
ALLOWED_ORIGIN = os.environ.get("ALLOWED_ORIGIN", "")     # e.g. https://yourdomain.com  (empty = allow all)
MAX_MATCHES = int(os.environ.get("MAX_MATCHES", "30"))     # CPU protection: raise after load-testing

WIN_SCORE = 5                 # first to this many goals wins
COUNTDOWN = 3.0               # seconds before the match starts
KICKOFF_PAUSE = 2.0           # seconds frozen after every goal
SPAWN_X = (330.0, 950.0)      # player 0 (blue, left)  /  player 1 (orange, right)
NAME_MAX, CHAT_MAX = 16, 120
CHAT_COOLDOWN = 0.4

# ---- abilities --------------------------------------------------------------
SHIELD, BOOST, SLOW = 0, 1, 2
ABILITY_TIME = 10.0           # seconds each ability lasts
SLOW_FACTOR = 0.35            # speed of the ball / opponent while slow time is active (1.0 = normal)
PICKUP_R = 17.0               # orb size (was 26). Also sent to the browser, so the drawing follows it
PICKUP_LIFE = 10.0            # an orb nobody takes disappears after this many seconds (was 20)
PICKUP_FIRST = (16.0, 26.0)   # first orb appears after this many seconds (random in range)
PICKUP_EVERY = (25.0, 42.0)   # then one orb every X seconds (was 18-32)
PICKUP_AIR_CHANCE = 0.65      # 65 % of orbs float in the air, 35 % sit on the floor
MAX_PICKUPS = 1               # at most this many orbs on the field

# ---- car-vs-car collision (3 circles per car) --------------------------------
CAR_CIRCLES = (-32.0, 0.0, 32.0)
CAR_CIRCLE_R = 18.0
CAR_CAR_RESTITUTION = 0.30

BASE = Path(__file__).resolve().parent
INDEX = next((p for p in (BASE / "static" / "index.html", BASE / "index.html") if p.is_file()), None)

ARENA = tl.Arena()            # used for the geometry that is sent to browsers
ARENA_INFO = {
    "L": ARENA.L, "R": ARENA.R, "T": ARENA.T, "B": ARENA.B,
    "gt": ARENA.goal_top, "gb": ARENA.goal_bot, "D": tl.GOAL_DEPTH, "r": tl.BALL_RADIUS,
    "bmax": BOOST_MAX, "ability": ABILITY_TIME, "pr": PICKUP_R,
    "seg": [[round(s.x0, 1), round(s.y0, 1), round(s.x1, 1), round(s.y1, 1), s.tag] for s in ARENA.segments],
}


def clean(s, n):
    """Printable characters only, collapsed spaces, max length."""
    if not isinstance(s, str):
        return ""
    s = "".join(ch for ch in s if ch.isprintable())
    return " ".join(s.split())[:n]


# =============================================================================
# PLAYER (one per websocket)
# =============================================================================
class Player:
    def __init__(self, ws):
        self.ws = ws
        self.name = None
        self.out = asyncio.Queue()
        self.match = None
        self.idx = 0
        self.inp = OInput()
        self.jump_edge = False
        self.last_chat = 0.0
        self.win_start = 0.0
        self.win_count = 0

    def send(self, text, droppable=False):
        if droppable and self.out.qsize() > 6:      # slow client: skip old snapshots instead of lagging the match
            return
        self.out.put_nowait(text)

    def send_json(self, obj):
        self.send(json.dumps(obj, separators=(",", ":")))

    async def pump(self):
        try:
            while True:
                text = await self.out.get()
                await self.ws.send_str(text)
        except (asyncio.CancelledError, ConnectionResetError, RuntimeError):
            pass


class NullParticles:
    """main.py's World spawns sparks; the server does not need them."""
    def emit_sparks(self, *a, **k): pass
    def emit_exhaust(self, *a, **k): pass
    def update(self, *a, **k): pass
    def clear(self): pass


# =============================================================================
# MATCH  (two cars + ball; re-uses the car/ball physics methods of main.py)
# =============================================================================
class Match:
    # borrowed unchanged from your World class -> physics edits in main.py apply online too
    _car_ball_overlap = tl.World._car_ball_overlap
    collide_car_ball = tl.World.collide_car_ball
    fix_squeeze = tl.World.fix_squeeze
    anti_stuck = tl.World.anti_stuck

    def __init__(self, a, b):
        self.players = [a, b]
        self.arena = tl.Arena()              # own copy: goal shields are added to / removed from it
        self.car1, self.car2 = OnlineCar(), OnlineCar()
        self.cars = (self.car1, self.car2)
        self.car = self.car1                 # attribute the borrowed methods read (swapped per call)
        self.ball = tl.Ball()
        self.particles = NullParticles()
        self.dbg = []
        self.last_hit = None
        self.stuck_timer = 0.0
        self.goal_timer = 0.0
        self.score = [0, 0]
        self.pending_goal = None
        self.events = []
        self.winner = None
        self.finished = False
        self.failsafe_count = 0
        self.n = 0
        self.freeze = COUNTDOWN
        self.ab = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]      # seconds left: shield, boost, slow  (per player)
        self.shield_seg = [None, None]
        self.pickups = []
        self.spawn_in = 0.0
        self.car_scale = [1.0, 1.0]
        self.ball_scale = 1.0
        self.respawn()
        for i, p in enumerate(self.players):
            p.match, p.idx = self, i
            p.jump_edge = False
            p.inp = OInput()
        self.broadcast({"t": "match", "names": [a.name, b.name], "arena": ARENA_INFO, "win": WIN_SCORE},
                       per_player=lambda p: {"you": p.idx})

    # ---------------------------------------------------------------- helpers
    def broadcast(self, obj, per_player=None):
        for p in self.players:
            o = dict(obj, **per_player(p)) if per_player else obj
            p.send_json(o)

    def spawn_car(self, i):
        car = self.cars[i]
        car.reset(SPAWN_X[i])
        car.facing = 1 if i == 0 else -1
        car.infinite_boost = False

    def respawn(self):
        """New round: cars, ball, abilities and orbs are reset."""
        self.spawn_car(0)
        self.spawn_car(1)
        self.ball.reset()
        self.stuck_timer = 0.0
        self.goal_timer = 0.0
        self.ab = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
        self.set_shield(0, False)
        self.set_shield(1, False)
        self.pickups = []
        self.car_scale = [1.0, 1.0]
        self.ball_scale = 1.0
        self.spawn_in = random.uniform(*PICKUP_FIRST)

    # ---------------------------------------------------------------- abilities
    def _shield_cells(self, s):
        C, M = tl.Arena.CELL, tl.Arena.MARGIN
        for cx in range(int((s.minx - M) // C), int((s.maxx + M) // C) + 1):
            for cy in range(int((s.miny - M) // C), int((s.maxy + M) // C) + 1):
                yield (cx, cy)

    def set_shield(self, side, on):
        """The shield is a real wall across the goal mouth (side 0 = left/blue goal, 1 = right/orange goal)."""
        a = self.arena
        if on and self.shield_seg[side] is None:
            if side == 0:
                s = tl.Segment(a.L, a.goal_bot, a.L, a.goal_top, "shield")      # normal points +x (into the field)
            else:
                s = tl.Segment(a.R, a.goal_top, a.R, a.goal_bot, "shield")      # normal points -x
            self.shield_seg[side] = s
            for c in self._shield_cells(s):
                a.grid.setdefault(c, []).append(s)
        elif not on and self.shield_seg[side] is not None:
            s, self.shield_seg[side] = self.shield_seg[side], None
            for c in self._shield_cells(s):
                lst = a.grid.get(c)
                if lst and s in lst:
                    lst.remove(s)

    def spawn_pickup(self):
        """Orb on the floor (35 %) or floating anywhere in the arena (65 %). Never inside a goal mouth,
        never touching a wall / ramp / ceiling, and never right on top of a car or the ball."""
        a = self.arena
        for _ in range(60):
            if random.random() < PICKUP_AIR_CHANCE:
                x = random.uniform(a.L + 50.0, a.R - 50.0)
                y = random.uniform(a.T + 50.0, a.B - 40.0)
                if not a.inside(x, y) or a.contacts(x, y, PICKUP_R + 22.0):      # keep clear of walls, corners, floor
                    continue
            else:
                x = random.uniform(a.L + tl.CORNER_R + 30.0, a.R - tl.CORNER_R - 30.0)
                y = a.B - PICKUP_R - 12.0
            if (x < a.L + 140.0 or x > a.R - 140.0) and a.goal_top - 30.0 < y < a.goal_bot + 30.0:
                continue                                                        # goal mouth area
            if any((c.pos.x - x) ** 2 + (c.pos.y - y) ** 2 < 120.0 ** 2 for c in self.cars):
                continue
            if (self.ball.pos.x - x) ** 2 + (self.ball.pos.y - y) ** 2 < 90.0 ** 2:
                continue
            self.pickups.append({"k": random.choice((SHIELD, BOOST, SLOW)), "x": x, "y": y, "t": PICKUP_LIFE})
            return

    def update_abilities(self, dt):
        for i in range(2):
            ab = self.ab[i]
            for k in range(3):
                if ab[k] > 0.0:
                    ab[k] = max(0.0, ab[k] - dt)
            self.cars[i].infinite_boost = ab[BOOST] > 0.0
            self.set_shield(i, ab[SHIELD] > 0.0)
        slow = [self.ab[0][SLOW] > 0.0, self.ab[1][SLOW] > 0.0]
        self.car_scale = [SLOW_FACTOR if slow[1 - i] else 1.0 for i in range(2)]   # my slow-time slows the OTHER car
        self.ball_scale = SLOW_FACTOR if (slow[0] or slow[1]) else 1.0
        for p in self.pickups:
            p["t"] -= dt
        self.pickups = [p for p in self.pickups if p["t"] > 0.0]
        self.spawn_in -= dt
        if self.spawn_in <= 0.0:
            if len(self.pickups) < MAX_PICKUPS:
                self.spawn_pickup()
            self.spawn_in = random.uniform(*PICKUP_EVERY)

    def collect_pickups(self):
        reach2 = (CAR_CIRCLE_R + PICKUP_R) ** 2
        for pk in list(self.pickups):
            who = None
            for i, car in enumerate(self.cars):
                for lx in CAR_CIRCLES:
                    p = car.local_to_world(lx, 0.0)
                    if (p.x - pk["x"]) ** 2 + (p.y - pk["y"]) ** 2 < reach2:
                        who = i
                        break
                if who is not None:
                    break
            if who is not None:
                self.pickups.remove(pk)
                self.ab[who][pk["k"]] = ABILITY_TIME
                self.events.append({"t": "pick", "i": who, "k": pk["k"]})

    # ---------------------------------------------------------------- physics
    def collide_cars(self):
        a, b = self.car1, self.car2
        R2 = 2.0 * CAR_CIRCLE_R
        pa = [a.local_to_world(x, 0.0) for x in CAR_CIRCLES]
        pb = [b.local_to_world(x, 0.0) for x in CAR_CIRCLES]
        best, best_depth = None, 0.0
        for p in pa:
            for q in pb:
                d = q - p
                depth = R2 - d.length()
                if depth > best_depth:
                    best_depth, best = depth, (p, q, d)
        if best is None:
            return
        p, q, d = best
        dist = d.length()
        n = d / dist if dist > 1e-6 else V2(0.0, -1.0)          # points car a -> car b
        cp = (p + q) * 0.5
        ra, rb = cp - a.pos, cp - b.pos
        va = V2(a.vel.x - a.omega * ra.y, a.vel.y + a.omega * ra.x)
        vb = V2(b.vel.x - b.omega * rb.y, b.vel.y + b.omega * rb.x)
        vn = (vb - va).dot(n)
        if vn < 0.0:
            e = CAR_CAR_RESTITUTION if -vn > tl.REST_SPEED else 0.0
            rna = ra.x * n.y - ra.y * n.x
            rnb = rb.x * n.y - rb.y * n.x
            inv = 1.0 / a.mass + 1.0 / b.mass + rna * rna / a.inertia + rnb * rnb / b.inertia
            j = -(1.0 + e) * vn / inv
            b.vel += n * (j / b.mass)
            a.vel -= n * (j / a.mass)
            b.omega += rnb * j / b.inertia
            a.omega -= rna * j / a.inertia
        corr = max(best_depth - 0.5, 0.0) * 0.5
        a.pos -= n * corr
        b.pos += n * corr

    def substep(self, dt, first):
        ball, arena = self.ball, self.arena
        for i, (car, pl) in enumerate(zip(self.cars, self.players)):
            car.step(dt * self.car_scale[i], pl.inp, first and pl.inp.jump_pressed)
        ball.step(dt * self.ball_scale)
        for car in self.cars:
            car.collide_arena(arena)
        ball.collide_arena(arena, dt * self.ball_scale, True, None)
        self.collide_cars()
        hit, last = False, None
        for car in self.cars:
            self.car = car
            if self.collide_car_ball(dt):
                hit, last = True, self.last_hit
                up = car.up()
                if last[2] * up.x + last[3] * up.y < -0.5:      # ball is under the car: bottom touches the ball
                    car.bottom_ball_t = 0.12
        self.car = self.car1
        self.last_hit = last
        if hit:
            ball.collide_arena(arena, dt * self.ball_scale, False, None)
            for car in self.cars:
                self.car = car
                self.fix_squeeze()
            self.car = self.car1
        self.anti_stuck(dt, hit)
        self.check_goal()

    def check_goal(self):
        if self.goal_timer > 0.0:
            return
        a, b = self.arena, self.ball.pos
        if a.goal_top < b.y < a.goal_bot:
            if b.x > a.R:                    # ball in the RIGHT goal (orange's) -> blue scores
                self.scored(0)
            elif b.x < a.L:                  # ball in the LEFT goal (blue's) -> orange scores
                self.scored(1)

    def scored(self, idx):
        self.score[idx] += 1
        self.pending_goal = idx
        self.goal_timer = tl.GOAL_RESET_TIME

    def step_world(self, dt):
        self.dbg = []
        self.update_abilities(dt)
        sub = dt / tl.SUBSTEPS
        for i in range(tl.SUBSTEPS):
            self.substep(sub, i == 0)
        self.collect_pickups()
        a = self.arena
        if not a.inside(self.ball.pos.x, self.ball.pos.y):
            self.failsafe_count += 1
            self.ball.reset()
        for i, car in enumerate(self.cars):
            if not a.inside(car.pos.x, car.pos.y):
                self.failsafe_count += 1
                self.spawn_car(i)
        if self.goal_timer > 0.0:
            self.goal_timer -= dt
            if self.goal_timer <= 0.0:
                if max(self.score) >= WIN_SCORE:
                    self.winner = 0 if self.score[0] > self.score[1] else 1
                else:
                    self.respawn()
                    self.freeze = KICKOFF_PAUSE

    # ---------------------------------------------------------------- network
    def snapshot(self):
        live = self.freeze <= 0.0
        cs = [[round(c.pos.x, 1), round(c.pos.y, 1), round(c.theta, 3), c.facing,
               1 if (c.boosting and live) else 0, round(c.wheel_angle, 2), int(c.boost_meter)] for c in self.cars]
        b = self.ball
        return json.dumps({"t": "s", "k": self.n, "c": cs,
                           "b": [round(b.pos.x, 1), round(b.pos.y, 1), round(b.ang, 3)],
                           "sc": self.score, "cd": round(max(self.freeze, 0.0), 1),
                           "ab": [[round(v, 1) for v in a] for a in self.ab],
                           "pk": [[p["k"], round(p["x"], 1), round(p["y"], 1), round(p["t"], 1)] for p in self.pickups]},
                          separators=(",", ":"))

    def tick(self):
        self.n += 1
        if self.freeze > 0.0:
            self.freeze -= tl.LOGIC_DT
            for p in self.players:
                p.jump_edge = False
        else:
            for p in self.players:
                p.inp.jump_pressed = p.jump_edge
                p.jump_edge = False
            self.step_world(tl.LOGIC_DT)
        snap = self.snapshot()
        for p in self.players:
            p.send(snap, droppable=True)
        if self.pending_goal is not None:
            g, self.pending_goal = self.pending_goal, None
            self.broadcast({"t": "goal", "by": g, "sc": self.score})
        while self.events:
            self.broadcast(self.events.pop(0))
        if self.winner is not None:
            self.finish(self.winner, "score")

    def chat(self, p, text):
        now = time.monotonic()
        text = clean(text, CHAT_MAX)
        if not text or now - p.last_chat < CHAT_COOLDOWN:
            return
        p.last_chat = now
        self.broadcast({"t": "chat", "i": p.idx, "n": p.name, "m": text})

    def finish(self, winner, why):
        if self.finished:
            return
        self.finished = True
        self.broadcast({"t": "over", "w": winner, "sc": self.score, "why": why})
        for p in self.players:
            p.match = None
        LOBBY.matches.discard(self)

    def player_left(self, p):
        if not self.finished:
            self.finish(1 - p.idx, "left")

    async def run(self):
        t_next = time.perf_counter()
        while not self.finished:
            self.tick()
            t_next += tl.LOGIC_DT
            now = time.perf_counter()
            if t_next > now:
                await asyncio.sleep(t_next - now)
            else:
                await asyncio.sleep(0)                  # let other matches run
                if now - t_next > 0.25:                 # fell far behind: do not "catch up" in a burst
                    t_next = now


# =============================================================================
# LOBBY / MATCHMAKING
# =============================================================================
class Lobby:
    def __init__(self):
        self.players = set()
        self.waiting = None
        self.matches = set()

    def enqueue(self, p):
        if p.match or not p.name or self.waiting is p:
            return
        if len(self.matches) >= MAX_MATCHES:
            p.send_json({"t": "err", "m": "All arenas are busy right now. Try again in a minute."})
            return
        w = self.waiting
        if w is not None and w is not p and not w.ws.closed:
            self.waiting = None
            pair = [w, p]
            random.shuffle(pair)
            m = Match(pair[0], pair[1])
            self.matches.add(m)
            asyncio.create_task(m.run())
        else:
            self.waiting = p
            p.send_json({"t": "queued"})

    def cancel(self, p):
        if self.waiting is p:
            self.waiting = None

    def remove(self, p):
        self.cancel(p)
        self.players.discard(p)
        if p.match:
            p.match.player_left(p)


LOBBY = Lobby()


def handle(p, raw):
    now = time.monotonic()
    if now - p.win_start > 1.0:                       # flood guard: max 120 messages / second
        p.win_start, p.win_count = now, 0
    p.win_count += 1
    if p.win_count > 120:
        return
    try:
        d = json.loads(raw)
    except ValueError:
        return
    if not isinstance(d, dict):
        return
    t = d.get("t")
    if t == "in":
        i = p.inp
        i.left, i.right, i.up = bool(d.get("l")), bool(d.get("r")), bool(d.get("u"))
        i.jump_held, i.boost = bool(d.get("j")), bool(d.get("b"))
        if d.get("p"):
            p.jump_edge = True
    elif t == "hello":
        p.name = clean(d.get("name"), NAME_MAX) or "Player%03d" % random.randint(0, 999)
        p.send_json({"t": "welcome", "name": p.name, "online": len(LOBBY.players)})
    elif t == "play":
        LOBBY.enqueue(p)
    elif t == "cancel":
        LOBBY.cancel(p)
    elif t == "leave":
        LOBBY.cancel(p)
        if p.match:
            p.match.player_left(p)
    elif t == "chat":
        if p.match:
            p.match.chat(p, d.get("m"))
    elif t == "ping":
        c = d.get("c")
        if isinstance(c, (int, float)):
            p.send_json({"t": "pong", "c": c})


async def ws_handler(request):
    if ALLOWED_ORIGIN and request.headers.get("Origin", "") != ALLOWED_ORIGIN:
        raise web.HTTPForbidden()
    ws = web.WebSocketResponse(heartbeat=20, max_msg_size=2048)
    await ws.prepare(request)
    p = Player(ws)
    LOBBY.players.add(p)
    pump = asyncio.create_task(p.pump())
    try:
        async for msg in ws:
            if msg.type == WSMsgType.TEXT:
                handle(p, msg.data)
            elif msg.type == WSMsgType.ERROR:
                break
    finally:
        LOBBY.remove(p)
        pump.cancel()
    return ws


async def stats_loop():
    while True:
        await asyncio.sleep(5)
        msg = json.dumps({"t": "stats", "online": len(LOBBY.players), "matches": len(LOBBY.matches)})
        for p in list(LOBBY.players):
            if not p.match:
                p.send(msg)


async def index(request):
    if INDEX is None:
        return web.Response(status=500, text="index.html not found.\nPut it in a folder named 'static' next to server.py:\n"
                                              "  %s" % (BASE / "static" / "index.html"))
    return web.FileResponse(INDEX, headers={"Cache-Control": "no-cache"})


async def health(request):
    return web.json_response({"ok": True, "online": len(LOBBY.players), "matches": len(LOBBY.matches)})


async def on_startup(app):
    app["stats_task"] = asyncio.create_task(stats_loop())


async def on_cleanup(app):
    app["stats_task"].cancel()


def make_app():
    app = web.Application()
    app.router.add_get("/", index)
    app.router.add_get("/ws", ws_handler)
    app.router.add_get("/health", health)
    app.on_startup.append(on_startup)
    app.on_cleanup.append(on_cleanup)
    return app


if __name__ == "__main__":
    print("Turbo League server")
    print("  main.py   :", getattr(tl, "__file__", "?"))
    print("  index.html:", INDEX or "NOT FOUND -> put it in a 'static' folder next to server.py")
    print("  open      : http://localhost:%d  (keep this window open)" % PORT)
    web.run_app(make_app(), host=HOST, port=PORT)
