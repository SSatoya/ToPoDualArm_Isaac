"""LeRobotへの書き込みを関節の制御周期から切り離す。"""
from dataclasses import dataclass
import json
from queue import SimpleQueue
from threading import BoundedSemaphore, Event, Thread

from topoarm_recording.episodes import Episodes


@dataclass(frozen=True)
class EpisodeResult:
    key: str
    accepted: int
    frames: int
    dropped: int


class EpisodeWriter:
    def __init__(self, root, names, *, fps, **options):
        self.root = root
        self.task = None
        self.frames = self.accepted = self.dropped = 0
        self.finishing = None
        self.cancel = None
        self.instant_discard = options.get("jpeg", False)
        self.error = ""
        self.jobs = SimpleQueue()
        self.results = SimpleQueue()
        self.slots = BoundedSemaphore(max(1, fps * 2))
        self.worker = Thread(target=self._write, args=(tuple(names), fps, options), name="lerobot-writer")
        self.worker.start()

    def button(self, key, task, *, packets=(), buffered_discard=0):
        if self.finishing or self.error:
            return False
        if self.task is None:
            if key == "A" and task.strip():
                self.task = task.strip()
                self.frames = self.dropped = 0
                self.cancel = Event()
                self.jobs.put(("begin", (self.task, self.cancel)))
            return False
        if key == "A" and not self.frames:
            return False
        instant = key == "B" and self.instant_discard
        self.finishing, self.task = (None if instant else key), None
        if instant:
            self.cancel.set()
        self.jobs.put(("finish", (key, packets, self.dropped, self.frames + buffered_discard)))
        self.cancel = None
        return True

    def frame(self, images, state, applied, servo_states=(), host_times=(), camera_valid=()):
        if self.task is None or self.error:
            return False
        if not self.slots.acquire(blocking=False):
            self.dropped += 1
            return False
        self.jobs.put(("frame", (dict(images), dict(state), dict(applied), tuple(servo_states),
                                 tuple(host_times), tuple(camera_valid))))
        self.frames += 1
        return True

    def completed(self):
        if self.results.empty():
            return None
        result = self.results.get()
        if self.finishing == result.key:
            self.finishing = None
        self.accepted = result.accepted
        return result

    def status(self, label):
        if self.error:
            return f"収録エラー: {self.error}"
        if self.finishing:
            return "保存中" if self.finishing == "A" else "棄却処理中"
        return label + (f"　保存キュー満杯による欠落 {self.dropped}" if self.task and self.dropped else "")

    def _write(self, names, fps, options):
        episodes = None
        try:
            episodes = Episodes(self.root, names, fps=fps, **options)
            cancel = None
            while (job := self.jobs.get()) is not None:
                operation, args = job
                if operation == "begin":
                    task, cancel = args
                    if not cancel.is_set():
                        episodes.button("A", task)
                elif operation == "frame":
                    try:
                        if not cancel.is_set():
                            episodes.frame(*args)
                    finally:
                        self.slots.release()
                else:
                    key, packets, dropped, frames = args
                    episodes.button(key, "")
                    if key == "A" and packets:
                        with (self.root / "udp-packets.jsonl").open("a") as file:
                            for sample in packets:
                                row = {"episode_index": episodes.accepted - 1,
                                       "received_monotonic_s": sample.monotonic_ns / 1e9,
                                       "leader_rad": sample.leader_position, "packet": sample.raw}
                                file.write(json.dumps(row, ensure_ascii=False) + "\n")
                    self.results.put(EpisodeResult(key, episodes.accepted, frames, dropped))
        except Exception as exc:
            self.error = str(exc)
            print(f"収録エラー: {exc}", flush=True)
        finally:
            if episodes is not None:
                try:
                    episodes.close()
                except Exception as exc:
                    self.error = str(exc)
                    print(f"収録終了時のエラー: {exc}", flush=True)

    def close(self):
        self.jobs.put(None)
        self.worker.join()
