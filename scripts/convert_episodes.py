"""Turn the cell's recordings into a dataset GR00T N1.7 can train on (LeRobot v2.1 + meta/modality.json).

    python scripts/convert_episodes.py data/episodes data/uf850_cable
    python scripts/convert_episodes.py data/episodes data/uf850_cable --splits data/steps.csv

data/episodes holds the downloaded episode folders (each with episode.json and bag/bag_0.mcap).
Only episodes marked as a success are used, see --unlabelled.

What one step holds:
  observation.state  6 joints (rad), the gripper's width (m)
  action             the 6 joint targets one step later (rad), the gripper: 0 = open, 1 = close
  the video of each camera, and the task's text

Long pauses are shortened to --max-pause seconds, so the policy doesn't learn to stand still.

--splits cuts a recording of the whole sequence into its steps. A csv file with this header:
  episode,start_s,end_s,task
The seconds count from the first step of the episode, where the robot and all cameras have started.
An episode that isn't in the file is used whole, with the task it was recorded with.

Needs: pip install -r requirements-policy.txt, and ffmpeg.
"""

import argparse
import csv
import json
import math
import shutil
import subprocess
from collections import Counter
from pathlib import Path

import cv2
import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

ROBOT_TYPE = "uf850_rg2ft"
HORIZON = 16  # GR00T's steps per prediction: a shorter episode is of no use
TARGET_MAX_AGE_S = 0.1  # no servo target this close: the arm's own position is the action
MOVED_RAD, MOVED_M = math.radians(0.1), 0.0005  # less than this is standing still
CHUNK = 1000
TOPICS = ["/robot/state", "/robot/servo_applied", "/gripper/state", "/gripper/command"]


def stamp(msg):
    """When it was measured (s, the cell's clock)."""
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def nearest(stamps, times):
    """For each time the index of the closest stamp."""
    after = np.clip(np.searchsorted(stamps, times), 1, max(len(stamps) - 1, 1))
    after = np.minimum(after, len(stamps) - 1)
    before = np.maximum(after - 1, 0)
    return np.where(times - stamps[before] <= stamps[after] - times, before, after)


def interpolate(times, stamps, values):
    return np.column_stack([np.interp(times, stamps, column) for column in values.T])


def load(folder):
    """episode.json, and each topic as a list of (time, what we need), in order of time."""
    info = json.loads((folder / "episode.json").read_text(encoding="utf-8"))
    names = info["robot"]["joint_names"]
    cameras = [camera["name"] for camera in info["cameras"]]
    images = {f"/cameras/{name}/image": name for name in cameras}
    found = {topic: [] for topic in [*TOPICS, *images]}
    with open(folder / "bag" / "bag_0.mcap", "rb") as file:
        reader = make_reader(file, decoder_factories=[DecoderFactory()])
        for _, channel, _, msg in reader.iter_decoded_messages(topics=list(found)):
            topic = channel.topic
            if topic == "/robot/state":
                value = list(msg.position)
            elif topic == "/robot/servo_applied":
                value = list(msg.position)
                if sorted(getattr(msg, "name", [])) == sorted(names):
                    by_name = dict(zip(msg.name, value))
                    value = [by_name[name] for name in names]
            elif topic == "/gripper/state":
                value = (msg.width, float(msg.grip_detected))
            elif topic == "/gripper/command":
                value = (msg.command, msg.width)
            else:
                value = bytes(msg.data)
            found[topic].append((stamp(msg), value))
    for rows in found.values():
        rows.sort(key=lambda row: row[0])
    for topic in ["/robot/state", "/gripper/state", *images]:
        if not found[topic]:
            raise ValueError(f"nothing recorded on {topic}")
    return info, found, {name: topic for topic, name in images.items()}


def columns(rows):
    return np.array([t for t, _ in rows]), np.array([value for _, value in rows], float)


def gripper_closed(times, commands, state_t, state, open_width):
    """For each time 1 when the gripper was last told to close, else 0. Before the first command: whether it
    was holding something or more closed than open."""
    i = nearest(state_t, times)
    closed = ((state[i, 1] > 0.5) | (state[i, 0] < open_width / 2)).astype(float)
    if commands:
        first = commands[0][0]
        closed[times < first] = closed[0]
    for t, (command, width) in commands:
        if command != "stop":  # stop: as it was
            closed[times >= t] = float(command == "close" or (command == "grip" and width < open_width / 2))
    return closed


def steps_of(folder):
    """The episode on one clock, a step per camera frame: info, fps, t, state, action, frames by camera."""
    info, found, topic_of = load(folder)
    robot_t, joints = columns(found["/robot/state"])
    grip_t, grip = columns(found["/gripper/state"])
    known = np.isfinite(grip[:, 0])
    if not known.any():
        raise ValueError("the gripper's width was never measured")
    grip_t, grip = grip_t[known], grip[known]
    camera_t = {name: np.array([t for t, _ in found[topic]]) for name, topic in topic_of.items()}

    fps = float(min(camera["fps"] for camera in info["cameras"]))
    start = max(robot_t[0], grip_t[0], *(t[0] for t in camera_t.values()))
    end = min(robot_t[-1], grip_t[-1], *(t[-1] for t in camera_t.values()))
    count = int((end - start) * fps)
    if count < HORIZON + 1:
        raise ValueError(f"only {max(count, 0)} usable steps")
    now = start + np.arange(count) / fps
    after = now + 1 / fps

    open_width = (info.get("gripper") or {}).get("open_width_m") or 0.1
    target = interpolate(after, robot_t, joints)
    if found["/robot/servo_applied"]:
        servo_t, servo = columns(found["/robot/servo_applied"])
        told = np.abs(servo_t[nearest(servo_t, after)] - after) <= TARGET_MAX_AGE_S
        target[told] = interpolate(after[told], servo_t, servo)
    closed = gripper_closed(after, found["/gripper/command"], grip_t, grip, open_width)

    frames, off = {}, 0.0
    for name, topic in topic_of.items():
        i = nearest(camera_t[name], now)
        off = max(off, float(np.abs(camera_t[name][i] - now).max()))
        frames[name] = [found[topic][k][1] for k in i]
    if off > 0.3:
        print(f"  WARNING: a camera paused for up to {2 * off:.1f} s")
    return {
        "info": info,
        "fps": fps,
        "t": now - start,
        "state": np.column_stack([interpolate(now, robot_t, joints), grip[nearest(grip_t, now), 0]]),
        "action": np.column_stack([target, closed]),
        "frames": frames,
    }


def without_pauses(state, action, longest):
    """The indices to keep: of a pause, only its first steps."""
    keep, still = [], 0
    since = 0  # the step everything is compared with: slow motion adds up
    for k in range(len(state)):
        moved = (
            np.abs(state[k, :-1] - state[since, :-1]).max() > MOVED_RAD
            or np.abs(action[k, :-1] - action[since, :-1]).max() > MOVED_RAD
            or abs(state[k, -1] - state[since, -1]) > MOVED_M
            or action[k, -1] != action[since, -1]
        )
        if moved:
            since, still = k, 0
        else:
            still += 1
        if still <= longest:
            keep.append(k)
    return np.array(keep)


def write_video(path, jpegs, fps):
    path.parent.mkdir(parents=True, exist_ok=True)
    first = cv2.imdecode(np.frombuffer(jpegs[0], np.uint8), cv2.IMREAD_COLOR)
    if first is None:
        raise ValueError("the first frame is no JPEG")
    height, width = first.shape[:2]
    command = ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24"]
    command += ["-s", f"{width}x{height}", "-r", f"{fps:g}", "-i", "-", "-c:v", "libx264", "-crf", "18"]
    command += ["-g", "10", "-pix_fmt", "yuv420p", str(path)]  # a key frame often: training reads at random
    image = first
    with subprocess.Popen(command, stdin=subprocess.PIPE) as ffmpeg:
        for jpeg in jpegs:
            decoded = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
            image = image if decoded is None else decoded  # a broken frame: the one before
            ffmpeg.stdin.write(image.tobytes())
    if ffmpeg.returncode:
        raise RuntimeError(f"ffmpeg failed on {path}")
    return height, width


def read_splits(path):
    splits = {}
    with open(path, newline="", encoding="utf-8-sig") as file:
        for row in csv.DictReader(file):
            part = (float(row["start_s"]), float(row["end_s"]), row["task"].strip())
            splits.setdefault(row["episode"].strip(), []).append(part)
    return splits


class Dataset:
    def __init__(self, root, longest_pause_s):
        self.root, self.longest_pause_s = root, longest_pause_s
        self.tasks, self.episodes, self.total = {}, [], 0
        self.fps = self.names = self.sizes = None

    def add(self, steps, task, source):
        index, fps = len(self.episodes), steps["fps"]
        names = steps["info"]["robot"]["joint_names"]
        if self.fps is None:
            self.fps, self.names = fps, names
        if (fps, names) != (self.fps, self.names):
            raise ValueError(f"{fps:g} fps, {names}: not as in the other episodes")
        keep = without_pauses(steps["state"], steps["action"], round(self.longest_pause_s * fps))
        if len(keep) < HORIZON + 1:
            raise ValueError(f"only {len(keep)} steps with motion")

        where = f"chunk-{index // CHUNK:03d}"
        sizes = {}
        for camera, jpegs in steps["frames"].items():
            path = self.root / "videos" / where / f"observation.images.{camera}" / f"episode_{index:06d}.mp4"
            sizes[camera] = write_video(path, [jpegs[k] for k in keep], fps)
        if self.sizes is None:
            self.sizes = sizes
        if sizes != self.sizes:
            raise ValueError(f"images {sizes}: not as in the other episodes")

        count, task_index = len(keep), self.tasks.setdefault(task, len(self.tasks))
        vectors = pa.list_(pa.float32())
        table = pa.table(
            {
                "observation.state": pa.array(steps["state"][keep].astype(np.float32).tolist(), vectors),
                "action": pa.array(steps["action"][keep].astype(np.float32).tolist(), vectors),
                "timestamp": pa.array(np.arange(count, dtype=np.float32) / np.float32(fps)),
                "frame_index": pa.array(np.arange(count)),
                "episode_index": pa.array(np.full(count, index)),
                "index": pa.array(self.total + np.arange(count)),
                "task_index": pa.array(np.full(count, task_index)),
            }
        )
        path = self.root / "data" / where / f"episode_{index:06d}.parquet"
        path.parent.mkdir(parents=True, exist_ok=True)
        pq.write_table(table, path)
        self.total += count
        self.episodes.append({"episode_index": index, "tasks": [task], "length": count, "source": source})
        return count

    def finish(self):
        meta = self.root / "meta"
        meta.mkdir(parents=True, exist_ok=True)
        joints = len(self.names)
        vector = {"dtype": "float32", "shape": [joints + 1], "names": [*self.names, "gripper"]}
        features = {"observation.state": vector, "action": vector}
        for camera, (height, width) in self.sizes.items():
            features[f"observation.images.{camera}"] = {
                "dtype": "video",
                "shape": [height, width, 3],
                "names": ["height", "width", "channels"],
                "info": {"video.fps": self.fps, "video.codec": "h264", "video.pix_fmt": "yuv420p"},
            }
        features["timestamp"] = {"dtype": "float32", "shape": [1], "names": None}
        for name in ["frame_index", "episode_index", "index", "task_index"]:
            features[name] = {"dtype": "int64", "shape": [1], "names": None}
        info = {
            "codebase_version": "v2.1",
            "robot_type": ROBOT_TYPE,
            "total_episodes": len(self.episodes),
            "total_frames": self.total,
            "total_tasks": len(self.tasks),
            "total_videos": len(self.episodes) * len(self.sizes),
            "total_chunks": (len(self.episodes) - 1) // CHUNK + 1,
            "chunks_size": CHUNK,
            "fps": self.fps,
            "splits": {"train": f"0:{len(self.episodes)}"},
            "data_path": "data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet",
            "video_path": "videos/chunk-{episode_chunk:03d}/{video_key}/episode_{episode_index:06d}.mp4",
            "features": features,
        }
        parts = {"arm": {"start": 0, "end": joints}, "gripper": {"start": joints, "end": joints + 1}}
        modality = {
            "state": parts,
            "action": parts,
            "video": {camera: {"original_key": f"observation.images.{camera}"} for camera in self.sizes},
            "annotation": {"human.task_description": {"original_key": "task_index"}},
        }
        (meta / "info.json").write_text(json.dumps(info, indent=4), encoding="utf-8")
        (meta / "modality.json").write_text(json.dumps(modality, indent=4), encoding="utf-8")
        for name, rows in {
            "episodes": self.episodes,
            "tasks": [{"task_index": i, "task": task} for task, i in self.tasks.items()],
        }.items():
            text = "".join(json.dumps(row) + "\n" for row in rows)
            (meta / f"{name}.jsonl").write_text(text, encoding="utf-8")


def prepare(output, overwrite):
    """An empty place for the dataset. GR00T keeps its statistics in it, so old and new never mix."""
    if not output.exists() or not any(output.iterdir()):
        return
    if not overwrite:
        raise SystemExit(f"{output} exists: take a new name, or --overwrite")
    info = output / "meta" / "info.json"
    if not info.exists() or json.loads(info.read_text(encoding="utf-8")).get("robot_type") != ROBOT_TYPE:
        raise SystemExit(f"{output} is no dataset of this program: not deleted")
    shutil.rmtree(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("episodes", type=Path, help="the folder with the downloaded episodes")
    parser.add_argument("output", type=Path, help="the dataset's folder, new")
    parser.add_argument("--splits", type=Path, help="csv: episode,start_s,end_s,task")
    parser.add_argument("--unlabelled", action="store_true", help="also episodes without an outcome")
    parser.add_argument("--max-pause", type=float, default=0.3, help="longest pause kept, s")
    parser.add_argument("--overwrite", action="store_true", help="replace the output")
    args = parser.parse_args()
    if not shutil.which("ffmpeg"):
        raise SystemExit("ffmpeg is missing")
    folders = sorted(path.parent for path in args.episodes.rglob("episode.json"))
    if not folders:
        raise SystemExit(f"no episode.json below {args.episodes}")
    splits = read_splits(args.splits) if args.splits else {}
    unknown = set(splits) - {folder.name for folder in folders}
    if unknown:
        raise SystemExit(f"in {args.splits}, but not below {args.episodes}: {', '.join(sorted(unknown))}")
    prepare(args.output, args.overwrite)

    dataset, starts, skipped = Dataset(args.output, args.max_pause), [], 0
    for folder in folders:
        outcome = json.loads((folder / "episode.json").read_text(encoding="utf-8")).get("outcome")
        if outcome != "success" and not (outcome is None and args.unlabelled):
            print(f"{folder.name}: skipped, outcome: {outcome or 'none (--unlabelled takes it)'}")
            skipped += 1
            continue
        try:
            steps = steps_of(folder)
        except Exception as error:  # one bad recording must not stop the others
            print(f"{folder.name}: SKIPPED, {error}")
            skipped += 1
            continue
        starts.append(steps["state"][0, :-1])
        for start, end, task in splits.get(folder.name, [(0.0, math.inf, steps["info"]["task"])]):
            chosen = (steps["t"] >= start) & (steps["t"] < end)
            part = {
                **steps,
                "state": steps["state"][chosen],
                "action": steps["action"][chosen],
                "frames": {
                    name: [jpeg for jpeg, used in zip(jpegs, chosen) if used]
                    for name, jpegs in steps["frames"].items()
                },
            }
            try:
                count = dataset.add(part, task, folder.name)
            except ValueError as error:
                print(f"{folder.name}: SKIPPED '{task}', {error}")
                skipped += 1
                continue
            print(f"{folder.name}: '{task}', {count} steps ({chosen.sum() - count} of pauses left out)")
    if not dataset.episodes:
        raise SystemExit("no usable episode")
    dataset.finish()

    print(f"\n{args.output}: {len(dataset.episodes)} episodes, {dataset.total / dataset.fps / 60:.1f} min, {skipped} skipped")
    for task, count in Counter(episode["tasks"][0] for episode in dataset.episodes).items():
        print(f"  {count:4d} x {task}")
    apart = np.degrees(np.ptp(np.array(starts), axis=0))
    for joint in np.flatnonzero(apart > 180):
        print(
            f"WARNING: joint {joint + 1} starts up to {apart[joint]:.0f} deg apart. The same pose with a joint turned "
            "by 360 deg looks different to the policy: start every recording from the same joints"
        )


if __name__ == "__main__":
    main()
