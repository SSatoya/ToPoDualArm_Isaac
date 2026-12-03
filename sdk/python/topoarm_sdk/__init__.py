"""ToPoDualArm実機1台のPythonバインディング。"""
from ._native import OfflineLimiter, load_config
from ._session import State
from .device import Device, VsidoDevice

__all__ = ["Device", "State", "OfflineLimiter", "load_config"]


def decode_vsido_status(payload, status_ids=()):
    """V-Sidoの状態をIDごとの位置・目標・速度・電流に変換する。"""
    from ._native import decode_vsido_status as decode

    return decode(payload, status_ids)
