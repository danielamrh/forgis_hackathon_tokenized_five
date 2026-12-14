"""The model runner's force stop: short spikes of the motor estimate pass, a lasting push or a touch stops the arm."""

import sys
import time
from pathlib import Path

import pytest

pytest.importorskip("msgpack_numpy")
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import run_policy as rp  # noqa: E402


class Arm:
    def __init__(self):
        self.force, self.stopped = 0.0, 0

    def state(self):
        return {"mode": "ready", "extras": {f"estimated_tcp_wrench_{i}": v for i, v in enumerate((0.0, 0.0, self.force))}}

    def stop(self):
        self.stopped += 1


class Tips:
    value = 0.0

    def force(self):
        return self.value


@pytest.fixture
def guard():
    arm, tips, made = Arm(), Tips(), []

    def make(**kw):
        g = rp.Guard(arm, np.zeros(3), 60.0, tips, 20.0, **kw)
        made.append(g)
        return arm, tips, g

    yield make
    for g in made:
        g.done.set()


def test_short_spikes_like_in_the_recordings_do_not_stop_the_arm(guard):
    arm, _, g = guard()
    for _ in range(5):
        arm.force = 96.0
        time.sleep(0.08)
        arm.force = 10.0
        time.sleep(0.1)
    assert g.why is None and arm.stopped == 0 and g.press.most == 96.0


def test_a_lasting_push_stops_the_arm(guard):
    arm, _, g = guard()
    arm.force = 80.0
    time.sleep(0.6)
    assert "pressed" in g.why and arm.stopped == 1


def test_a_touch_at_the_open_fingertips_stops_quickly_but_gripping_does_not(guard):
    arm, tips, g = guard()
    tips.value = 30.0
    time.sleep(0.3)
    assert "touched" in g.why and arm.stopped == 1
    _, _, closed = guard(is_open=lambda: False)
    time.sleep(0.3)
    assert closed.why is None


def test_touch_compares_with_the_start(monkeypatch):
    monkeypatch.setattr(rp, "FoxgloveSource", lambda host, on_sample: None)
    t = rp.Touch("nowhere")
    t.sample("left", [5.0, 0, 0, 0, 0, 0]), t.sample("right", [-3.0, 0, 0, 0, 0, 0])
    assert t.zero() and t.force() == 0.0
    t.sample("left", [5.0, 12.0, 0, 0, 0, 0])
    assert t.force() == pytest.approx(12.0)


class Mover(Arm):
    """move_l only lifts: it jumps to a pose above the start, where the second part begins."""

    def __init__(self, joints, width=0.1):
        super().__init__()
        self.joints, self.width, self.moved, self.after_lift = list(joints), width, [], None

    def state(self):
        return super().state() | {"position": self.joints, "tcp_pose": [*rp.fingertips(self.joints), 1.0, 0.0, 0.0, 0.0]}

    def gripper_state(self):
        return {"width": self.width, "grip_detected": False}

    def move_l(self, pose, speed):
        self.moved.append(("up", pose, speed))
        self.joints = list(self.after_lift)

    def move_j(self, joints, speed):
        self.moved.append(("start", joints, speed))
        self.joints = list(joints)


def start_b():
    import json
    return json.loads(rp.PICKUP.read_text(encoding="utf-8"))["B"]["start_joints"]


LOW = [-1.061, -0.633, -1.051, 2.352, 0.261, 4.661]          # between the fingers, 44 mm high: the real case


def test_go_to_start_lifts_first_then_turns(monkeypatch):
    answers = iter(["go", "go"])
    monkeypatch.setattr("builtins.input", lambda _: next(answers))
    arm = Mover(LOW)
    arm.after_lift = np.array(start_b()) + [0, 0.15, 0, 0.2, 0, -0.2]
    low = rp.fingertips(LOW)
    assert rp.go_to_start(arm, arm, "B", None) is None
    (first, pose, speed), second = arm.moved
    assert first == "up" and pose[:2] == pytest.approx(low[:2]) and pose[2] == pytest.approx(0.1) and speed == rp.LIFT_SPEED
    assert second == ("start", start_b(), rp.START_SPEED)
    assert rp.go_to_start(arm, arm, "B", None) is None and len(arm.moved) == 2         # already there


def test_go_to_start_refuses_without_go_or_with_a_closed_gripper(monkeypatch):
    monkeypatch.setattr("builtins.input", lambda _: "no")
    for arm, why in ((Mover(LOW), "nothing moved"), (Mover(LOW, width=0.006), "not open")):
        with pytest.raises(SystemExit, match=why):
            rp.go_to_start(arm, arm, "B", None)
        assert not arm.moved


def test_a_touch_on_the_way_up_ends_it_before_the_turn(monkeypatch):
    monkeypatch.setattr("builtins.input", lambda _: "go")
    arm, tips = Mover(LOW), Tips()
    arm.after_lift = start_b()

    def move_l(pose, speed):
        tips.value = 30.0
        time.sleep(0.4)

    arm.move_l = move_l
    assert "touched" in rp.go_to_start(arm, arm, "B", tips) and arm.stopped == 1 and not arm.moved


def test_the_start_positions_are_where_the_recordings_began():
    assert 1000 * rp.fingertips(start_b()) == pytest.approx([236.9, -566.3, 73.4], abs=1.0)


def test_the_arm_has_arrived_when_the_model_says_close_twice():
    here = np.array(start_b())
    still, moving = np.tile(here, (16, 1)), np.array([here + [0, -0.006 * k, 0, 0, 0, 0] for k in range(16)])
    opened, closed, later = np.zeros(16), np.ones(16), np.r_[np.zeros(9), np.ones(7)]
    v = rp.CloseVote(0.4)
    assert not v.arrived(opened, moving, here, 0.25)
    assert not v.arrived(closed, still, here, 0.25) and v.arrived(closed, still, here, 0.25)
    assert not v.arrived(opened, moving, here, 0.25) and v.votes == 0
    for _ in range(4):
        assert not v.arrived(later, moving, here, 0.25)          # still on the way down: it closes there, not here
    assert not v.arrived(later, still, here, 0.25) and v.arrived(later, still, here, 0.25)


def test_back_over_the_sc_plug_before_closing():
    sc, sfp = "pick up the SC connector", "pull the SFP end out of its holder"
    arm = Mover(start_b())
    goal, moves = rp.fingertips(start_b()), []
    arm.move_l = lambda pose, speed: moves.append((pose, speed))

    def at(dx, dy):
        arm.state = lambda: {"mode": "ready", "tcp_pose": [goal[0] + dx, goal[1] + dy, 0.019, 1.0, 0.0, 0.0, 0.0]}
    at(-0.003, -0.008)                                                   # where the arm stood on 13 Dec
    assert rp.over_the_plug(arm, arm, sfp, None) is None and not moves
    assert rp.over_the_plug(arm, arm, sc, None) is None
    (pose, speed), = moves
    assert pose[:3] == pytest.approx([goal[0], goal[1], 0.019]) and pose[3:] == [1.0, 0.0, 0.0, 0.0] and speed == rp.SLIDE_SPEED
    at(0, -0.025)
    assert "beside" in rp.over_the_plug(arm, arm, sc, None) and len(moves) == 1


def test_the_gripper_is_asked_again_when_it_stayed_open(monkeypatch, capsys):
    monkeypatch.setattr(rp.time, "sleep", lambda s: None)

    class Hand:
        width, asked = 0.1, 0

        def gripper_move(self, width, force):
            self.asked += 1
            if self.asked == 1:
                raise RuntimeError("gripper_move: failed, the gripper at 0.0 mm")
            self.width = 0.006

        def gripper_state(self):
            return {"width": self.width, "grip_detected": self.width < 0.05}
    hand = Hand()
    assert rp.close_gripper(hand, 20) and hand.asked == 2 and "something gripped" in capsys.readouterr().out


SFP = "pull the SFP end out of its holder"


class Servo(Mover):
    """Follows servo targets at once."""

    def servo_start(self):
        return "on"

    def servo_stop(self):
        return "off"

    def servo(self, times, positions):
        self.joints = list(positions[min(5, len(positions) - 1)])


def test_the_model_pulls_until_the_plug_is_out_and_never_opens():
    import types
    up = np.array([0, 0.03, 0, 0, 0, 0])                                  # J2 lifts
    arm = Servo(rp.pickup_of(SFP)["start_joints"])
    eyes = types.SimpleNamespace(look=lambda: {"at": time.monotonic(), "joints": np.array(arm.joints)})
    grip = types.SimpleNamespace(closed=True, want=lambda a: pytest.fail("the gripper must not move while pulling"))
    args = types.SimpleNamespace(max_delta_deg=12, max_force=60, max_touch=20, seconds=8, every=0.05, floor=0.0, task=SFP,
                                 stop_at_close=True)
    caps = {"joint_min": [-7] * 6, "joint_max": [7] * 6}
    model = lambda seen, task: (np.array([seen["joints"] + up * (k + 1) / 16 for k in range(16)]), np.zeros(16))  # noqa: E731
    start = rp.fingertips(arm.joints)
    assert rp.drive(arm, arm, eyes, model, args, caps, grip, None, 0.028) == rp.PULLED
    assert 0.028 <= np.linalg.norm(rp.fingertips(arm.joints) - start) < 0.045


def test_pull_in_a_line():
    arm, moves = Mover(rp.pickup_of(SFP)["start_joints"]), []
    arm.move_l = lambda pose, speed: moves.append((pose, speed))
    at = arm.state()["tcp_pose"]
    assert rp.pull_in_a_line(arm, arm, rp.pickup_of(SFP)["pull_mm"], 60) == rp.PULLED
    (pose, speed), = moves
    assert 1000 * (np.array(pose[:3]) - at[:3]) == pytest.approx([9, 31, 24]) and pose[3:] == at[3:] and speed == rp.PULL_SPEED
