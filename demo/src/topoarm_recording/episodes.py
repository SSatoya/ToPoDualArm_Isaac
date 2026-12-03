"""採用した試行だけを同じLeRobotデータセットに追加する。"""
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from lerobot.datasets import LeRobotDataset
from PIL import Image


class Episodes:
    def __init__(self, root, names, fps=20, *, bam=False, hardware_timing=False,
                 camera_sides=("left", "front", "right"), jpeg=False):
        self.root = root
        self.names = list(names)
        features = {key: dict(dtype="float32", shape=(len(names),), names=self.names)
                    for key in ("action", "observation.state")}
        self.hardware_timing = hardware_timing
        if hardware_timing:
            features["observation.host_time_s"] = dict(dtype="float64", shape=(2 + len(camera_sides),),
                names=["state", "command", *camera_sides])
            features["observation.camera_valid"] = dict(dtype="bool", shape=(len(camera_sides),),
                names=list(camera_sides))
        self.bam_fields = ("velocity", "current", "pwm", "voltage", "temperature", "torque_enabled",
                           "hardware_error", "realtime_tick", "goal", "position_trajectory",
                           "velocity_trajectory") if bam else ()
        for field in self.bam_fields:
            features[f"observation.bam.{field}"] = features["observation.state"].copy()
        features.update({f"observation.images.{side}": dict(dtype="image", shape=(240, 320, 3),
                         names=["height", "width", "channels"]) for side in camera_sides})
        self.jpeg = jpeg
        self.image_writer_threads = 0 if jpeg else 3
        self.data = LeRobotDataset.create("local/topoarm", fps, features, root=root,
                                          robot_type="topoarm", use_videos=False,
                                          image_writer_threads=self.image_writer_threads)
        self.staging = self.episode = None
        self.task = None
        self.frames = 0
        self.accepted = 0

    def button(self, key, task):
        if self.task is None:
            if key == "A" and task.strip():
                if self.data is None:
                    self.data = LeRobotDataset.resume("local/topoarm", root=self.root,
                                                      image_writer_threads=self.image_writer_threads)
                if self.jpeg:
                    meta = self.data.meta
                    self.staging = TemporaryDirectory(dir=self.root, prefix=".episode-jpeg-")
                    self.episode = {name: [] for name in meta.features}
                    self.episode.update(size=0, task=[], episode_index=meta.total_episodes)
                self.task = task.strip()
                self.frames = 0
            return False
        if key == "A":
            if not self.frames:
                return False
            self.data.save_episode(episode_data=self.episode)
            # 採用時点でParquetの末尾とエピソード索引を確定する。
            self.data.finalize()
            self.data = None
            self.accepted += 1
        elif not self.jpeg:
            self.data.clear_episode_buffer()
        self._clear_staging()
        self.task = None
        return True

    def frame(self, images, state, applied, servo_states=(), host_times=(), camera_valid=()):
        if self.task is None:
            return
        row = {key: np.array([values[n] for n in self.names], dtype=np.float32)
               for key, values in (("action", applied), ("observation.state", state))}
        for side, image in images.items():
            if self.jpeg:
                file = Path(self.staging.name) / f"{self.frames:08d}-{side}.jpg"
                if isinstance(image, bytes):
                    file.write_bytes(image)
                else:
                    Image.fromarray(image).save(file, quality=95)
                image = str(file)
            row[f"observation.images.{side}"] = image
        if self.hardware_timing:
            row["observation.host_time_s"] = np.asarray(host_times, dtype=np.float64)
            row["observation.camera_valid"] = np.asarray(camera_valid, dtype=np.bool_)
        if self.bam_fields:
            joints = {joint.name: joint for joint in servo_states}
            for field in self.bam_fields:
                row[f"observation.bam.{field}"] = np.array(
                    [getattr(joints[name], field) for name in self.names], dtype=np.float32)
        if self.jpeg:
            row.update(task=self.task, frame_index=self.frames, timestamp=self.frames / self.data.meta.fps)
            for name, value in row.items():
                self.episode[name].append(value)
            self.episode["size"] += 1
        else:
            self.data.add_frame({**row, "task": self.task})
        self.frames += 1

    def close(self):
        try:
            if self.data is not None:
                if self.task is not None and not self.jpeg:
                    self.data.clear_episode_buffer()
                self.data.finalize()
        finally:
            self._clear_staging()

    def _clear_staging(self):
        if self.staging is not None:
            self.staging.cleanup()
            self.staging = self.episode = None
