import sys
import types
from pathlib import Path

import pytest
import yaml

pytest.importorskip("msgpack_numpy")
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import carry_to_port as cp  # noqa: E402

START = [-0.98709, -0.783028, -1.394216, 2.918839, 0.5184, 4.216626]          # SFP plug out of its holder, 13 Dec
PORT = [-1.349757, -0.773579, -1.58879, 3.81898, 0.701684, 4.703254]


class Arm:
    def __init__(self, width=0.0135):
        self.q, self.width, self.moves = np.array(START), width, []

    def state(self):
        return {"mode": "ready", "position": list(self.q), "tcp_pose": [*cp.tool(self.q)[:3, 3], 1.0, 0.0, 0.0, 0.0]}

    def capabilities(self):
        return {"joint_min": [-6.2] * 6, "joint_max": [6.2] * 6}

    def gripper_state(self):
        return {"width": self.width}

    def move_l(self, pose, speed):
        goal = cp.tool(self.q)
        goal[:3, 3] = pose[:3]
        self.q = cp.joints_for(goal, self.q)
        self.moves.append("line")

    def move_j(self, q, speed):
        self.q = np.array(q)
        self.moves.append("turn")

    def stop(self):
        pass


@pytest.fixture
def poses(tmp_path, monkeypatch):
    f = tmp_path / "poses.yaml"
    f.write_text(yaml.safe_dump({"poses": {"port_A": {"joints": PORT}}}), encoding="utf-8")
    monkeypatch.setattr(cp, "POSES", f)
    monkeypatch.setattr("builtins.input", lambda _: "go")


TIPS = types.SimpleNamespace(zero=lambda: True, force=lambda: 0.5)


def test_up_across_turn_down_and_stops_above_the_port(poses):
    arm = Arm()
    cp.run(arm, lambda: arm, TIPS, types.SimpleNamespace(end="A", move=True, max_touch=20))
    assert arm.moves == ["line", "line", "turn", "line"]
    port, end = cp.tool(PORT), cp.tool(arm.q)
    assert 1000 * (end[:3, 3] - port[:3, 3]) == pytest.approx([0, 0, 65], abs=0.1)
    assert end[:3, :3] == pytest.approx(port[:3, :3], abs=1e-4)
    stops = cp.plan(np.array(START), np.array(PORT), cp.WAY["A"])
    up, over, turned, _ = (cp.tool(q) for _, q in stops)
    assert over[:3, :3] == pytest.approx(up[:3, :3], abs=1e-4)                   # across without turning
    assert over[:3, 3] == pytest.approx(turned[:3, 3], abs=1e-5)                 # then only turning
    assert cp.lowest(stops[1][1], stops[2][1]) > 0.26                            # stays above the card
    assert max(np.abs(b - a).max() for (_, a), (_, b) in zip(stops, stops[1:])) < 1.1


def test_moves_nothing_without_move_or_without_a_plug(poses):
    arm = Arm()
    cp.run(arm, lambda: arm, TIPS, types.SimpleNamespace(end="A", move=False, max_touch=20))
    empty = Arm(width=0.1)
    with pytest.raises(SystemExit, match="no plug"):
        cp.run(empty, lambda: empty, TIPS, types.SimpleNamespace(end="A", move=True, max_touch=20))
    assert not arm.moves and not empty.moves
