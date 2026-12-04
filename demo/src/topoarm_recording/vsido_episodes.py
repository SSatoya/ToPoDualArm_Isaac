"""V-Sidoリーダーのグリッパーで収録を操作し、保存操作を収録から除く。"""
from collections import deque
from math import isfinite, radians
from time import monotonic

from topoarm_recording.episode_writer import EpisodeWriter


GESTURE_MARGIN_S = .15
DOUBLE_CLICK_S = 2.
BUFFER_S = 2.5  # 一度目の動きの手前までさかのぼって収録を切る。
MAX_INPUT_GAP_S = .15
CLOSED_RAD = radians(3)
OPEN_RAD = radians(4.5)
MAX_CLICK_OPEN_RAD = radians(28)


class GripperDoubleClick:
    def __init__(self):
        self.reset()

    def reset(self):
        self.last_seen = None
        self.closed = False
        self.opened_at = None
        self.first_click = None

    def update(self, stamp, width):
        if width is None or not isfinite(width):
            self.reset()
            return None
        if self.last_seen is not None:
            if stamp <= self.last_seen:
                return None
            if stamp - self.last_seen > MAX_INPUT_GAP_S:
                self.reset()
        self.last_seen = stamp
        if width > MAX_CLICK_OPEN_RAD:
            self.closed = False
            self.opened_at = self.first_click = None
        elif self.closed and width >= OPEN_RAD:
            self.closed = False
            self.opened_at = stamp
        elif not self.closed and width <= CLOSED_RAD:
            self.closed = True
            opened_at, self.opened_at = self.opened_at, None
            if opened_at is None or not .015 <= stamp - opened_at <= .8:
                self.first_click = None
                return None
            if self.first_click is not None and stamp - self.first_click <= DOUBLE_CLICK_S:
                first, self.first_click = self.first_click, None
                return first
            self.first_click = opened_at
        return None


class VsidoEpisodes(EpisodeWriter):
    def __init__(self, root, names, fps, camera_sides, follower_joints, leader_ids, gripper_closed):
        super().__init__(root, names, fps=fps, hardware_timing=True, camera_sides=camera_sides, jpeg=True)
        self.grippers = {}
        for key, side, name, sign in (("A", "right", "R_gripper_joint", 1), ("B", "left", "L_gripper_joint", -1)):
            if name in leader_ids and name in follower_joints:
                follower = follower_joints[name]
                closed = gripper_closed.get(side, follower.min if sign > 0 else follower.max)
                self.grippers[key] = (name, GripperDoubleClick(), sign, closed)
        self.pending = deque()
        self.packets = []
        self.start_after = float("-inf")

    @property
    def buffered_frames(self):
        return self.frames + len(self.pending)

    def gesture(self, sample):
        event = None
        for key, (name, detector, sign, closed) in self.grippers.items():
            angle = (sample.leader_position or {}).get(name)
            width = None if angle is None else sign * (angle - closed)
            received = sample.monotonic_ns / 1e9
            began = detector.update(received, width)
            if began is not None and (key == "A" or self.task is not None):
                event = (key, received, began - GESTURE_MARGIN_S)
        return event

    def capture(self, sample, images, camera_times):
        if self.task is None:
            return
        received = sample.monotonic_ns / 1e9
        self.flush_before(received - BUFFER_S)
        host_times = (received, received, *camera_times)
        if min(host_times) > self.start_after:
            self.pending.append((sample, images.copy(), host_times))

    def flush_before(self, cutoff):
        # 画像・実測・指令・UDPの記録をフレーム単位でまとめて確定する。
        while self.pending and max(self.pending[0][2]) < cutoff:
            sample, images, host_times = self.pending.popleft()
            if self.frame(images, sample.position, sample.goal, host_times=host_times,
                          camera_valid=[True] * len(images)):
                self.packets.append(sample)

    def button(self, key, task, *, gesture_at=None, cutoff=None):
        idle = self.task is None
        if not idle and key == "A":
            self.flush_before(float("inf") if cutoff is None else cutoff)
        finished = super().button(key, task, packets=tuple(self.packets) if key == "A" and not idle else (),
                                  buffered_discard=len(self.pending) if key == "B" else 0)
        # フレームがまだない試行で保存操作をしても、ジェスチャー自体は収録しない。
        if finished or (idle and self.task is not None) or gesture_at is not None:
            self.pending.clear()
            self.packets.clear()
            self.start_after = monotonic() if gesture_at is None else gesture_at + GESTURE_MARGIN_S
            for _, detector, _, _ in self.grippers.values():
                detector.reset()
        return finished
