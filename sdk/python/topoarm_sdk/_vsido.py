"""バイラテラルモードの関節状態を読み取る。"""
import time
from pathlib import Path

import yaml

from ._native import VsidoSocket, decode_vsido_status, load_config
from ._session import PositionSession, State


class BilateralDevice(PositionSession):
    def __init__(self, path, *, leader_path, peer_address="", bind_address="0.0.0.0",
                 receive_port=8886, command_port=8888, startup_zero=False,
                 follower_ids=None, leader_ids=None, hardware_verified=None):
        path = Path(path).resolve()
        hardware = yaml.safe_load(path.read_text())
        if "hardware" in hardware:
            path = path.parent / hardware["hardware"]
            hardware = yaml.safe_load(path.read_text())
        self.hardware = path
        self.cfg = load_config(str(path))
        leader = yaml.safe_load(Path(leader_path).read_text())
        leader_joints = {**leader["joints"], **leader.get("pan_tilt", {}).get("joints", {})}
        self.follower_ids = self._ids(follower_ids, {joint.name: joint.id for joint in self.cfg.joints})
        self.leader_ids = self._ids(leader_ids, {name: joint["id"] for name, joint in leader_joints.items()})
        self.status_ids = tuple(hardware.get("vsido", {}).get("status_ids", ()))
        if set(self.follower_ids.values()) & set(self.leader_ids.values()):
            raise ValueError("V-SidoのリーダーとフォロワーのIDが重複しています")
        if type(startup_zero) is not bool or (startup_zero and not peer_address):
            raise ValueError("V-Sidoの初回送信には送信先が必要です")
        for port in (receive_port, command_port):
            if type(port) is not int or not 1 <= port <= 65535:
                raise ValueError("V-SidoのUDPポートが不正です")
        self.startup_count = len(self.follower_ids) if startup_zero else 0
        self.socket = VsidoSocket(bind_address, peer_address, receive_port, command_port)
        self.required = set(self.follower_ids.values())
        super().__init__(self.follower_ids, "leader", .15)

    @staticmethod
    def _ids(mapping, known):
        if mapping is None:
            return known
        if not isinstance(mapping, dict) or not mapping or not mapping.keys() <= known.keys():
            raise ValueError("V-SidoのID表には関節名を指定してください")
        ids = tuple(mapping.values())
        if any(type(i) is not int or not 1 <= i <= 253 for i in ids) or len(set(ids)) != len(ids):
            raise ValueError("V-SidoのID表に無効または重複したIDがあります")
        return {name: mapping[name] for name in known if name in mapping}

    def _connect(self):
        self.socket.open(self.startup_count)

    def _read(self):
        for _ in range(32):
            datagram = self.socket.receive()
            if datagram is None:
                break
            payload, age = datagram
            if not payload or age > self.timeout:
                continue
            stamp = time.monotonic_ns() - round(age * 1e9)
            axes = decode_vsido_status(payload, self.status_ids)
            if missing := self.required - axes.keys():
                raise ValueError(f"V-SidoのフォロワーID欠落: {sorted(missing)}")
            return State(
                {name: axes[axis][0] for name, axis in self.follower_ids.items()}, stamp, True,
                goal={name: axes[axis][1] for name, axis in self.follower_ids.items()},
                leader_position={name: axes[axis][0] for name, axis in self.leader_ids.items() if axis in axes},
                raw=payload.decode("ascii"),
            )
        raise BlockingIOError("V-Sidoの受信キューに新しい状態がありません")

    def _close(self):
        self.socket.close()
