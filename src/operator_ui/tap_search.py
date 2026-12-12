"""Tap search: find the port opening by touching it, for a noisy force signal.

A normal spiral search slides the plug over the port's face and reads the force all the time. Our force is an
estimate from motor currents: while the arm moves it jumps by 40-115 N with no contact at all. So here the arm
only measures while it STANDS STILL:

  1. go above the opening (3 mm before the taught entry_X pose), stop, measure = zero
  2. go down to entry_X (plug tip about 2 mm inside the opening), stop, measure
  3. little force  -> the plug is in the opening: push it to port_X, 1 mm at a time
     a lot of force -> it stands on the face: lift, go to the next spiral point, try again
  4. stuck on the way in -> wiggle sideways, push again
  5. touched something in the first few mm -> it was no real entry: the plug sits higher in the gripper than
     when entry_X was taught. Tap that much deeper from now on and go on searching

Directions follow the line entry_X -> port_X, so it works for the vertical SC port and for a tilted one.
Every measured force goes to the event list: use it to tune the limits "tap" and "push" (configs/limits.json).
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass


@dataclass
class TapParams:
    above_mm: float = 3.0        # height over the entry pose for the zero measurement
    pitch_mm: float = 0.6        # distance between two spiral points
    radius_mm: float = 2.0       # the search ends here: 37 points, about 2 minutes
    speed: float = 0.005         # m/s, tapping and pushing
    step_mm: float = 1.0         # push this far between two measurements
    false_entry_mm: float = 4.0  # resistance this early: the plug never was in the opening
    seated_mm: float = 2.0       # resistance this close to the taught end: that IS the end
    wiggle_mm: float = 1.0
    max_wiggles: int = 3
    settle_s: float = 0.25       # wait after a stop, then average the force
    samples: int = 8


def ring_points(pitch: float, radius: float) -> list[tuple[float, float]]:
    """Grid points from the centre outwards, ring by ring (the order a spiral visits them)."""
    n = int(radius / pitch)
    pts = [(i * pitch, j * pitch) for i in range(-n, n + 1) for j in range(-n, n + 1)]
    pts = [p for p in pts if math.hypot(*p) <= radius + 1e-9]
    return sorted(pts, key=lambda p: (round(math.hypot(*p), 6), math.atan2(p[1], p[0])))


class TapSearch:
    def __init__(self, ctx, entry, port, axes, force_limit_error, params: TapParams | None = None):
        self.ctx, self.p = ctx, params or TapParams()
        self.entry, self.port = list(entry), list(port)
        self.u, self.w = axes                          # two directions across the insertion axis
        self.travel = math.dist(entry[:3], port[:3])   # m, from the entry to the plug's end position
        self.axis = [(b - a) / self.travel for a, b in zip(entry[:3], port[:3])]
        self.ForceLimit = force_limit_error            # the force guard stopped a move
        self.deeper = 0.0                              # m, see false_entry_mm
        self.zero: list[float] = [0.0, 0.0, 0.0]

    # ----- small building blocks
    def at(self, depth_mm: float, off=(0.0, 0.0)) -> list[float]:
        """A pose depth_mm behind the entry (negative: in front of it), shifted sideways by off (mm)."""
        d = depth_mm / 1000.0
        return [self.entry[k] + self.axis[k] * d + (self.u[k] * off[0] + self.w[k] * off[1]) / 1000.0
                for k in range(3)] + self.port[3:]

    def move(self, pose) -> bool:
        """False when the force guard stopped the arm on the way."""
        guard = self.ctx.robot.guard
        guard.begin("insert move", new_path=False)     # may start under load: allowed to back out
        try:
            self.ctx.move_l(pose, self.p.speed)
            return True
        except self.ForceLimit:
            return False

    def measure(self) -> list[float]:
        """The force while the arm stands still."""
        time.sleep(self.p.settle_s)
        got = []
        for _ in range(self.p.samples):
            self.ctx.check()
            f = self.ctx.force()
            if f and None not in f:
                got.append(f)
            time.sleep(0.02)
        if not got:
            raise self.ForceLimit("no force data: tap search not possible", recoverable=False)
        return [sum(f[k] for f in got) / len(got) for k in range(3)]

    def contact(self, moved_ok: bool) -> float:
        """Force above the zero. A move stopped by the guard always counts as contact."""
        c = math.dist(self.measure(), self.zero)
        self.ctx.runner.peak = max(self.ctx.runner.peak, c)
        self.ctx.robot.tries.note_peak(c)
        return c if moved_ok else max(c, self.ctx.robot.guard.limit("insert move"))

    # ----- the search
    def run(self) -> None:
        guard, p = self.ctx.robot.guard, self.p
        points = ring_points(p.pitch_mm, p.radius_mm)
        for n, off in enumerate(points, 1):
            deep = self.deeper * 1000
            # 1 mm higher first, then down: the zero is measured after the same kind of move as the tap
            if not (self.move(self.at(deep - p.above_mm - 1, off)) and self.move(self.at(deep - p.above_mm, off))):
                raise self.ForceLimit("contact above the port: is something in the way?", recoverable=False)
            guard.tare()
            self.zero = self.measure()
            c = self.contact(self.move(self.at(deep, off)))
            limit = guard.limit("insert tap")
            where = f"tap {n}/{len(points)} at {off[0]:+.1f} / {off[1]:+.1f} mm: {c:.0f} N"
            if c > limit:
                self.ctx.event(f"{where} > {limit:.0f} N, on the face → next point")
                continue
            self.ctx.event(f"{where}, opening found → push in", "recovery" if n > 1 else "info")
            if self.push(off, deep):
                return
        self.move(self.at(self.deeper * 1000 - p.above_mm, (0, 0)))
        raise self.ForceLimit(f"opening not found within {p.radius_mm:.0f} mm: check the grip and the taught poses",
                              recoverable=False)

    def push(self, off, start_mm: float) -> bool:
        """Push to the end position. False: it was no real entry, go on searching."""
        p, end, wiggles, depth = self.p, self.travel * 1000, 0, start_mm
        while depth < end - 1e-6:
            nxt = min(depth + p.step_mm, end)
            c = self.contact(self.move(self.at(nxt, off)))
            early = nxt - start_mm <= p.false_entry_mm  # the first mm go in easily, or it is not the opening
            if c <= self.ctx.robot.guard.limit("insert tap" if early else "insert push"):
                depth = nxt
                continue
            if end - nxt <= p.seated_mm:
                self.ctx.event(f"end stop at {nxt:.0f} of {end:.0f} mm, {c:.0f} N: plug is in", "success")
                return True
            if early:
                self.deeper = max(0.0, nxt - 1.0) / 1000.0
                self.ctx.event(f"{c:.0f} N after {nxt - start_mm:.0f} mm: no real entry → tap {nxt - 1:.0f} mm deeper",
                               "recovery")
                return False
            if wiggles >= p.max_wiggles:
                raise self.ForceLimit(f"stuck at {nxt:.0f} of {end:.0f} mm after {wiggles} wiggles ({c:.0f} N)")
            wiggles += 1
            self.ctx.event(f"stuck at {nxt:.0f} of {end:.0f} mm ({c:.0f} N) → wiggle {wiggles}/{p.max_wiggles}",
                           "recovery")
            self.wiggle(depth, off)
        missing = math.dist(self.ctx.tcp()[:3], self.at(end, off)[:3]) * 1000
        if missing > 1.0:
            raise self.ForceLimit(f"the arm stopped {missing:.1f} mm before the end")
        self.ctx.event(f"end position reached ({end:.0f} mm)", "success")
        return True

    def wiggle(self, depth_mm: float, off) -> None:
        """A little back to take the pressure off, then left, right, forward, back, and to the middle again."""
        a = self.p.wiggle_mm
        for du, dw in ((0, 0), (a, 0), (-a, 0), (0, a), (0, -a), (0, 0)):
            self.move(self.at(depth_mm - 0.5, (off[0] + du, off[1] + dw)))
