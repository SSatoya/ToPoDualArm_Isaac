"""推論中の観測・予測チャンク・指令を、制御周期を止めずに保存する。"""
import csv
from datetime import datetime
import json
from queue import SimpleQueue
from threading import Thread

import numpy as np
from PIL import Image

MAX_BACKLOG = 2000
TICK_FIELDS = ("time_s", "phase", "model", "smooth", "chunk_stamps_s")
PREDICTION_FIELDS = ("id", "issued_s", "done_s", "infer_ms", "model", "used")


class InferenceLog:
    """「推論開始」から「停止」までを1回の実行として、保存先の下に時刻名のフォルダで残す。"""

    def __init__(self, root, joints, *, hz, replan_hz, config=None):
        self.root = root
        self.joints = tuple(joints)
        self.meta = {"joints": self.joints, "command_hz": hz, "replan_hz": replan_hz, "config": config}
        self.run = None
        self.dropped = self.predictions = 0
        self.error = ""
        self.jobs = SimpleQueue()
        root.mkdir(parents=True, exist_ok=True)
        self.worker = Thread(target=self._write, name="inference-log")
        self.worker.start()

    def running(self, active, model):
        """推論の開始・停止に合わせて実行フォルダを切り替える。"""
        if active and self.run is None:
            self.run = self.root / datetime.now().strftime("%Y%m%d-%H%M%S")
            self.dropped = self.predictions = 0
            self.jobs.put(("begin", (self.run, model)))
            print(f"推論ログ開始: {self.run}", flush=True)
        elif not active and self.run is not None:
            self.jobs.put(("end", (self.dropped,)))
            print(f"推論ログ保存: {self.run}（予測 {self.predictions} 回、欠落 {self.dropped}）", flush=True)
            self.run = None

    def tick(self, now, phase, model, smooth, chunk_stamps, state, target, applied, current=None):
        """制御周期ごとの実測角・モデルの目標・SDKが受理した指令を残す。"""
        if self.run is None or not self._room():
            return
        self.jobs.put(("tick", (now, phase, model, int(smooth), ";".join(f"{s:.6f}" for s in chunk_stamps),
                                state, target, applied, current)))

    def prediction(self, issued, done, infer_ms, model, used, state, images, image_stamps, chunk):
        """モデルに渡した画像・状態と、出力チャンクの全行を残す。"""
        if self.run is None or not self._room():
            return
        self.predictions += 1
        self.jobs.put(("prediction", (issued, done, infer_ms, model, int(used), dict(state), dict(images),
                                      dict(image_stamps), chunk)))

    def close(self):
        self.running(False, None)
        self.jobs.put(None)
        self.worker.join()

    def _room(self):
        if self.error or self.jobs.qsize() >= MAX_BACKLOG:
            self.dropped += 1
            return False
        return True

    def _write(self):
        folder = ticks = tick_file = prediction_file = predictions = None
        count = 0

        def finish(dropped):
            nonlocal folder
            if folder is None:
                return
            tick_file.close()
            prediction_file.close()
            (folder / "summary.json").write_text(json.dumps(
                {"predictions": count, "dropped": dropped}, ensure_ascii=False, indent=2) + "\n")
            folder = None

        try:
            while (job := self.jobs.get()) is not None:
                operation, args = job
                if operation == "begin":
                    folder, model = args
                    (folder / "predictions").mkdir(parents=True)
                    (folder / "meta.json").write_text(json.dumps(
                        {**self.meta, "started": folder.name, "model": model},
                        ensure_ascii=False, indent=2, default=str) + "\n")
                    tick_file = (folder / "ticks.csv").open("w", newline="")
                    ticks = csv.writer(tick_file)
                    ticks.writerow((*TICK_FIELDS, *(f"{kind}.{name}" for kind in
                                                    ("state", "target", "applied", "current")
                                                    for name in self.joints)))
                    prediction_file = (folder / "predictions.csv").open("w", newline="")
                    predictions = csv.writer(prediction_file)
                    predictions.writerow((*PREDICTION_FIELDS, "image_age_ms"))
                    count = 0
                elif operation == "end":
                    finish(*args)
                elif folder is None:
                    continue
                elif operation == "tick":
                    *head, state, target, applied, current = args
                    head[0] = f"{head[0]:.6f}"
                    ticks.writerow((*head, *(
                        "" if values is None or values.get(name) is None else f"{values[name]:.6f}"
                        for values in (state, target, applied, current) for name in self.joints)))
                else:
                    issued, done, infer_ms, model, used, state, images, image_stamps, chunk = args
                    stem = folder / "predictions" / f"{count:06d}"
                    np.savez_compressed(stem.with_suffix(".npz"), chunk=chunk.astype(np.float32),
                                        state=np.array([state[n] for n in self.joints], dtype=np.float32))
                    for side, image in images.items():
                        Image.fromarray(image).save(f"{stem}-{side}.jpg", quality=90)
                    ages = ";".join(f"{side}={(issued - stamp) * 1000:.1f}"
                                    for side, stamp in image_stamps.items())
                    predictions.writerow((count, f"{issued:.6f}", f"{done:.6f}", f"{infer_ms:.1f}",
                                          model, used, ages))
                    count += 1
                    # 止まった直後に読めるよう、予測ごとに書き出す。
                    tick_file.flush()
                    prediction_file.flush()
            finish(self.dropped)
        except Exception as exc:
            self.error = str(exc)
            print(f"推論ログのエラー: {exc}", flush=True)
