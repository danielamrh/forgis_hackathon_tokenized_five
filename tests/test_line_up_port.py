import sys
from pathlib import Path

import pytest
import yaml

pytest.importorskip("msgpack_numpy")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import line_up_port as lp  # noqa: E402

PORT = {"joints": [-1.67, -1.195, -1.641, 4.546, 1.021, 3.772], "tcp_pose": [0.195, -0.7349, 0.0164, 0.1, 0.8, -0.1, 0.5]}


def test_poses_are_straight_above_the_port_and_the_old_file_stays(tmp_path, monkeypatch):
    f = tmp_path / "poses.yaml"
    f.write_text("# head\n" + yaml.safe_dump({"poses": {"port_B": PORT, "start_B": PORT}}), encoding="utf-8")
    monkeypatch.setattr(lp, "POSES", f)
    monkeypatch.setattr(sys, "argv", ["x"])
    lp.main()
    assert "via_B" not in f.read_text(encoding="utf-8")                  # only shown
    monkeypatch.setattr(sys, "argv", ["x", "--write"])
    lp.main()
    new = yaml.safe_load(f.read_text(encoding="utf-8"))["poses"]
    assert new["port_B"] == PORT and new["start_B"] == PORT and (tmp_path / "poses_before.yaml").exists()
    at = lp.tool(PORT["joints"])
    for name, up in lp.ABOVE.items():
        there = lp.tool(new[name]["joints"])
        assert there[:3, 3] - at[:3, 3] == pytest.approx([0, 0, up], abs=1e-5)
        assert there[:3, :3] == pytest.approx(at[:3, :3], abs=1e-4)
        assert new[name]["tcp_pose"][2] == pytest.approx(0.0164 + up) and new[name]["tcp_pose"][3:] == PORT["tcp_pose"][3:]


def test_port_a_gets_its_poses_straight_above_it():
    new = lp.lined_up({"port_A": PORT, "port_B": PORT}, "A")
    assert list(new) == list(lp.ABOVE_A) and new["entry_A"]["tcp_pose"][2] == pytest.approx(0.0164 + 0.016)
    assert all(p["tcp_pose"][:2] == PORT["tcp_pose"][:2] and p["tcp_pose"][3:] == PORT["tcp_pose"][3:] for p in new.values())


def test_deeper_grip_moves_only_start_a_along_the_plug():
    new = lp.deeper({"start_A": PORT}, 18)
    move = [1000 * (a - b) for a, b in zip(new["start_A"]["tcp_pose"][:3], PORT["tcp_pose"][:3])]
    assert list(new) == ["start_A"] and sum(v * v for v in move) ** 0.5 == pytest.approx(18, abs=0.01) and move[2] < -10
    there, at = lp.tool(new["start_A"]["joints"]), lp.tool(PORT["joints"])
    assert 1000 * (there[:3, 3] - at[:3, 3]) == pytest.approx(move, abs=0.01)
    assert there[:3, :3] == pytest.approx(at[:3, :3], abs=1e-4)
