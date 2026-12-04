"""読み取り専用のSDK接続を専用スレッドで所有する。"""
from collections import deque
from threading import Event, Lock, Thread
from time import monotonic_ns


class JointReader:
    def __init__(self, device, *, backlog=0):
        self.device = device
        self.pending = deque(maxlen=backlog)
        self.lock = Lock()
        self.stop = Event()
        self.ready = Event()
        self.latest = None
        self.leader_stamp = 0
        self.error = ""

    def __enter__(self):
        self.worker = Thread(target=self._run, name="sdk-joint-read")
        self.worker.start()
        return self

    def __exit__(self, *exc):
        self.stop.set()
        self.worker.join()

    def drain(self):
        with self.lock:
            samples = tuple(self.pending)
            self.pending.clear()
            return samples

    def _run(self):
        while not self.stop.is_set():
            try:
                with self.device:
                    self._read_loop()
            except (OSError, RuntimeError, ValueError) as exc:
                self.error = str(exc)
                self.latest = None
                self.leader_stamp = 0
                self.ready.clear()
                with self.lock:
                    self.pending.clear()
                self.stop.wait(1.)

    def _read_loop(self):
        deadline = monotonic_ns()
        while not self.stop.is_set():
            try:
                sample = self.device.read()
            except BlockingIOError:
                self.stop.wait(.002)
                continue
            except ValueError as exc:
                self.error = str(exc)
                self.stop.wait(.002)
                continue
            self.latest = sample
            if sample.leader_position:
                self.leader_stamp = sample.monotonic_ns
            self.error = ""
            with self.lock:
                self.pending.append(sample)
            self.ready.set()
            if not self.pending.maxlen:
                now = monotonic_ns()
                deadline = max(now, deadline + 10_000_000)
                self.stop.wait((deadline - now) / 1e9)

    def position(self):
        sample = self.latest
        if sample is None or not 0 <= monotonic_ns() - sample.monotonic_ns <= self.device.timeout * 1e9:
            raise RuntimeError(self.error or "リーダーの関節状態を待機中")
        return sample.position
