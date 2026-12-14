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

With the sensors in the fingertips (RG2-FT) the force is MEASURED there: the change of the force along the pads, in any
direction, so a wrong sign or axis can't hide a contact. They also stop the arm during a move ("fingertip move"); the
motor estimate stays on as a second, coarse limit. At the end comes a tug test: pull back a little with the gripper
closed, a latched plug holds against it. Without fingertip data: the motor estimate as before, and no tug test.

Directions follow the line entry_X -> port_X, so it works for the vertical SC port and for a tilted one.
Every measured force goes to the event list: use it to tune the limits "insert ..." and "fingertip ..." (configs/limits.json).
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
    slipped_mm: float = 4.0      # the same when wiggling did not help: the plug sits a few mm lower in the grip than taught
    wiggle_mm: float = 1.0
    max_wiggles: int = 3
    settle_s: float = 0.25       # wait after a stop, then average the force
    samples: int = 8
    tug_mm: float = 0.8          # tug test: this far back after the push has gone
    tug_relax_mm: float = 3.0    # at most this far back until the push has gone
    tug_n: float = 2.0           # this much resistance: the plug is latched


def pads(change: list[float]) -> float:
    """Force along the two pads, N, whatever its direction: [left x, left y, right x, right y] -> sum of both."""
    return math.hypot(*change[:2]) + math.hypot(*change[2:])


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
        self.tips = ctx.robot.fingertip.shear() is not None
        self.pushed: list[float] = [0.0] * 4           # the strongest push measured at the fingertips
        self.depth = 0.0                               # mm, where the push ended

    def limit(self, what: str) -> float:
        return self.ctx.robot.guard.limit(f"{'fingertip' if self.tips else 'insert'} {what}")

    def touch(self) -> float:
        """For the guard, during a move. No fresh values: more than any limit, so the arm stops."""
        now = self.ctx.robot.fingertip.shear()
        return 999.0 if now is None else pads([a - b for a, b in zip(now, self.zero)])

    # ----- small building blocks
    def at(self, depth_mm: float, off=(0.0, 0.0)) -> list[float]:
        """A pose depth_mm behind the entry (negative: in front of it), shifted sideways by off (mm)."""
        d = depth_mm / 1000.0
        return [self.entry[k] + self.axis[k] * d + (self.u[k] * off[0] + self.w[k] * off[1]) / 1000.0
                for k in range(3)] + self.port[3:]

    def move(self, pose) -> bool:
        """False when the force guard stopped the arm on the way."""
        guard = self.ctx.robot.guard
        for again in (True, False):
            guard.begin("carry" if self.tips else "insert move", new_path=False)     # may start under load: allowed to back out
            try:
                self.ctx.move_l(pose, self.p.speed)
                return True
            except self.ForceLimit:
                trip = guard.last_trip or {}
            if not self.tips or trip.get("sensor") == "fingertips" or self.touch() > self.limit("push"):
                return False
            what = f"motor estimate {trip.get('contact_n', 0):.0f} N, but only {self.touch():.0f} N at the fingertips"
            if not again:
                raise self.ForceLimit(f"{what}, twice: does the arm or the gripper touch something?", recoverable=False)
            self.ctx.event(f"{what} → once more", "recovery")

    def measure(self) -> list[float]:
        """The force while the arm stands still."""
        time.sleep(self.p.settle_s)
        got = []
        for _ in range(self.p.samples):
            self.ctx.check()
            f = self.ctx.robot.fingertip.shear() if self.tips else self.ctx.force()
            if f and None not in f:
                got.append(f)
            time.sleep(0.02)
        if not got:
            raise self.ForceLimit("no force data: tap search not possible", recoverable=False)
        return [sum(f[k] for f in got) / len(got) for k in range(len(got[0]))]

    def retare(self) -> None:
        """Zero in free air."""
        self.ctx.robot.guard.tare()
        if self.tips:
            self.ctx.robot.tare_fingertip_quiet()      # the display
        self.zero = self.measure()

    def contact(self, moved_ok: bool) -> float:
        """Force above the zero. A move stopped by the guard always counts as contact."""
        change = [a - b for a, b in zip(self.measure(), self.zero)]
        c = pads(change) if self.tips else math.hypot(*change)
        if self.tips and c > pads(self.pushed):
            self.pushed = change
        self.ctx.runner.peak = max(self.ctx.runner.peak, c)
        self.ctx.robot.tries.note_peak(c)
        return c if moved_ok else max(c, self.limit("move"))

    # ----- the search
    def run(self) -> bool | None:
        """True: the plug is in and latched. False: in, but the tug test felt no latch. None: not tested."""
        guard = self.ctx.robot.guard
        self.ctx.event("force from the fingertip sensors" if self.tips else
                       "no fingertip data: force from the motor estimate, no tug test", "info" if self.tips else "recovery")
        try:
            if self.tips:
                self.zero = self.measure()
                guard.touch, guard.touch_limit = self.touch, self.limit("move")
            self.search()
            if not self.tips:
                return None
            latched = self.tug()
            if not latched and pads(self.pushed) < self.p.tug_n:
                raise self.ForceLimit("went all the way down without touching anything: the plug is BESIDE the port. "
                                      "Teach the port again", recoverable=False)
            return latched
        finally:
            guard.touch = None

    def search(self) -> None:
        p = self.p
        points = ring_points(p.pitch_mm, p.radius_mm)
        for n, off in enumerate(points, 1):
            deep = self.deeper * 1000
            # 1 mm higher first, then down: the zero is measured after the same kind of move as the tap
            if not (self.move(self.at(deep - p.above_mm - 1, off)) and self.move(self.at(deep - p.above_mm, off))):
                raise self.ForceLimit("contact above the port: is something in the way?", recoverable=False)
            self.retare()
            self.pushed = [0.0] * 4
            c = self.contact(self.move(self.at(deep, off)))
            limit = self.limit("tap")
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
            self.depth, self.off = nxt, off
            early = nxt - start_mm <= p.false_entry_mm  # the first mm go in easily, or it is not the opening
            if c <= self.limit("tap" if early else "push"):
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
            if wiggles >= p.max_wiggles and end - nxt <= p.slipped_mm:
                self.ctx.event(f"goes no further than {nxt:.0f} of {end:.0f} mm ({c:.0f} N), wiggling does not help: taken as the end",
                               "recovery")
                return True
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

    def tug(self) -> bool:
        """Back until the push has gone, then tug_mm more. A latch pulls against it; afterwards back to the end."""
        p = self.p

        def pull() -> float:
            """N against the direction of the push before; no clear push before: any force."""
            change = [a - b for a, b in zip(self.measure(), self.zero)]
            if pads(self.pushed) < 1.0:
                return pads(change)
            sides = [(change[i:i + 2], self.pushed[i:i + 2]) for i in (0, 2)]
            return -sum((c[0] * q[0] + c[1] * q[1]) / (math.hypot(*q) or 1.0) for c, q in sides)

        back = 0.0
        while pull() < -1.0 and back < p.tug_relax_mm:     # still pressed in
            back += 0.5
            self.move(self.at(self.depth - back, self.off))
        self.move(self.at(self.depth - back - p.tug_mm, self.off))
        n = pull()
        self.move(self.at(self.depth, self.off))
        ok = n >= p.tug_n
        self.ctx.event(f"tug test {back + p.tug_mm:.1f} mm back: {n:.1f} N, " + ("latched" if ok else "NO latch felt"),
                       "success" if ok else "recovery")
        return ok

    def wiggle(self, depth_mm: float, off) -> None:
        """A little back to take the pressure off, then left, right, forward, back, and to the middle again."""
        a = self.p.wiggle_mm
        for du, dw in ((0, 0), (a, 0), (-a, 0), (0, a), (0, -a), (0, 0)):
            self.move(self.at(depth_mm - 0.5, (off[0] + du, off[1] + dw)))
