"""The mission: cable end A from its holder into port A, over to holder B, cable end B into port B.

It drives nothing itself. Every step runs as a skill run (skills.py) on the robot's one motion worker, with the same
force guard, STOP, retries and log as the buttons next to it. In between the arm is free: while the mission waits for
a person, jogging, the gripper and freedrive work as usual.

It waits for a person after a failed step, after a plug that went in without a latch felt, and in step mode after
every step. STOP ends the mission. After a plan by the team (orchestrator.py with hooks), fitted to this backend.
"""

from __future__ import annotations

import threading
import time

TITLES = {"GO": "Drive to holder {}", "PULL": "Grip and pull out cable {}", "CARRY": "Carry to port {}",
          "INSERT": "Insert into port {}", "RELEASE": "Let go at port {}"}
SKILLS = {"GO": ["to_start"], "PULL": ["grasp", "extract"], "CARRY": ["transfer", "align"], "INSERT": ["insert"],
          "RELEASE": ["verify", "leave"]}
TIMEOUT_S = {"GO": 120, "PULL": 240, "CARRY": 120, "INSERT": 420, "RELEASE": 90}
NEEDED = ("approach_start", "start", "approach_port", "port")


class _End(Exception):
    """result of the mission"""


class Mission:
    def __init__(self, robot):
        self.robot = robot
        self.running = False
        self.stopped = threading.Event()
        self.answered = threading.Event()
        self.answer = ""
        self.choices: list[str] = []
        self.s = {"steps": [], "waiting": "", "result": "", "order": []}
        self.began = self.took = 0.0

    # ----- buttons
    def missing(self, order) -> list[str]:
        return [f"{n}_{e}" for e in order for n in NEEDED if not self.robot.poses.get(f"{n}_{e}")]

    def start(self, who: str, order: list[str], step_mode: bool) -> None:
        self.stopped.clear()
        self.choices = []
        self.s = {"order": order, "step_mode": step_mode, "waiting": "", "result": "",
                  "steps": [{"name": f"{k}_{e}", "kind": k, "end": e, "title": TITLES[k].format(e), "state": "pending"}
                            for e in order for k in SKILLS]}
        self.running, self.began = True, time.time()
        threading.Thread(target=self._run, args=(who,), name="mission", daemon=True).start()

    def decide(self, what: str) -> bool:
        """continue, retry, skip_to_insert or abort. False: not offered now."""
        if what not in self.choices:
            return False
        self.answer, self.choices = what, []
        self.answered.set()
        return True

    def stop(self) -> None:
        self.stopped.set()
        self.answered.set()

    def status(self) -> dict:
        return {**self.s, "running": self.running, "choices": list(self.choices),
                "elapsed_s": round(time.time() - self.began if self.running else self.took)}

    # ----- the mission's own thread
    def _log(self, text: str, kind: str = "info") -> None:
        self.robot.log("mission", text, kind)

    def _wait(self, why: str, choices: list[str]) -> str:
        self.answered.clear()
        self.s["waiting"], self.choices = why, choices
        self._log(f"waiting: {why}", "recovery")
        if not self.stopped.is_set():
            self.answered.wait()
        self.s["waiting"], self.choices = "", []
        if self.stopped.is_set():
            raise _End("stopped")
        self._log(f"operator: {self.answer}")
        if self.answer == "abort":
            raise _End("aborted")
        return self.answer

    def _do(self, who: str, st: dict) -> str:
        """Runs one step. Returns "" or why it failed."""
        robot, runner = self.robot, self.robot.skills
        plan = [(st["end"], skill) for skill in SKILLS[st["kind"]]]
        try:
            job = robot.run_steps(who, st["title"], plan)
        except Exception as e:  # noqa: BLE001  (Refused: busy, motors off, ...: say it, and Retry when it is solved)
            return str(e)
        late, end = "", time.time() + TIMEOUT_S[st["kind"]]
        while not job["over"].wait(0.05):
            if time.time() > end and not late:
                late = f"not finished after {TIMEOUT_S[st['kind']]} s"
                runner.cancel.set()
                try:
                    robot.cell.stop()
                except Exception:  # noqa: BLE001
                    late += " and STOP did not reach the cell: use the e-stop"
        if self.stopped.is_set():
            raise _End("stopped")
        return late or job["error"]

    def _run(self, who: str) -> None:
        robot, steps, result = self.robot, self.s["steps"], "failed"
        own_try = False
        try:
            self._log(f"start: {' → '.join(self.s['order'])}" + (", step by step" if self.s["step_mode"] else ""))
            own_try = not robot.tries.current
            if own_try:
                robot.tries.start(who, f"mission {'+'.join(self.s['order'])}")
            i = 0
            while i < len(steps):
                if self.stopped.is_set():
                    raise _End("stopped")
                st = steps[i]
                st["state"] = "active"
                why = self._do(who, st)
                if why:
                    st["state"] = "failed"
                    skip = ["skip_to_insert"] if st["kind"] in ("GO", "PULL", "CARRY") else []
                    if self._wait(f"{st['title']}: {why}", ["retry", *skip, "abort"]) == "skip_to_insert":
                        robot.grips.pop(st["end"], None)     # placed by hand: nobody knows how the plug is held
                        j = next(k for k, s in enumerate(steps) if s["name"] == f"CARRY_{st['end']}")
                        for s in steps[i:j]:
                            s["state"] = "skipped"
                        i = j
                    continue
                if st["kind"] == "INSERT" and robot.skills.latched.get(st["end"]) is not True:
                    felt = "no latch felt" if robot.skills.latched.get(st["end"]) is False else "no tug test"
                    if self._wait(f"Port {st['end']}: plug at its end position, but {felt}. Tug by hand: Continue lets go, "
                                  "Retry inserts again", ["continue", "retry", "abort"]) == "retry":
                        continue
                    st["state"] = "done"
                else:
                    st["state"] = "done"
                    if self.s["step_mode"] and i < len(steps) - 1:
                        self._wait(f"done: {st['title']}. Next: {steps[i + 1]['title']}", ["continue", "abort"])
                i += 1
            result = "success"
        except _End as e:
            result = str(e)
        except Exception as e:  # noqa: BLE001  (a bug here must not leave "running" on)
            result = f"failed: {type(e).__name__}: {e}"
        finally:
            for st in steps:
                if st["state"] == "active":
                    st["state"] = "failed"
            self.took = time.time() - self.began
            self.choices, self.s["waiting"], self.s["result"] = [], "", result
            self._log(f"{result} after {self.took:.0f} s")
            if own_try and robot.tries.current:
                robot.tries.end(result == "success", "" if result == "success" else result)
            self.running = False
