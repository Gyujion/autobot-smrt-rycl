#!/usr/bin/env python3
"""
SmolVLM2-500M recognition check with Intel RealSense D435 (full frame, no boxes).

- Camera on -> classifies automatically every --interval s: can / plastic bottle / paper / nothing
- Set ground truth with number keys, the result is scored and logged
    1 = can   2 = plastic bottle   3 = paper   4 = nothing   0 = no GT (display only)
  After a GT key, scoring waits --settle s (time to take your hand away).
  After --per-class trials for the current GT, scoring pauses automatically -> change object, press key.
- space : pause / resume scoring
- q/ESC : quit -> prints accuracy + confusion matrix, saves summary.json

Output: results/vlm_check/<YYYYmmdd_HHMMSS>/ (trials.jsonl, frames/, summary.json)
Env: .venv_vlm (Python 3.12, torch 2.11+cu128, transformers 5.24.1, pyrealsense2, opencv-python)
VRAM: ~1.0-1.3 GiB (bf16)
"""
import argparse
import datetime as dt
import json
import time
from collections import Counter
from pathlib import Path

import cv2
import numpy as np
import torch
from PIL import Image
from transformers import AutoModelForImageTextToText, AutoProcessor

MODEL_ID = "HuggingFaceTB/SmolVLM2-500M-Video-Instruct"
LABELS = ["can", "plastic bottle", "paper", "nothing"]
KEYS = {ord("1"): "can", ord("2"): "plastic bottle", ord("3"): "paper", ord("4"): "nothing", ord("0"): None}
PROMPT = ("What is the main object on the table in this image? "
          "Answer with exactly one of: can, plastic bottle, paper, nothing.")


class Cam:
    def __init__(self, w, h, fps):
        import pyrealsense2 as rs
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, w, h, rs.format.bgr8, fps)
        dev = self.pipe.start(cfg).get_device()
        self.info = {"name": dev.get_info(rs.camera_info.name),
                     "serial": dev.get_info(rs.camera_info.serial_number),
                     "usb": dev.get_info(rs.camera_info.usb_type_descriptor)}
        for _ in range(15):  # auto-exposure warm-up
            self.pipe.wait_for_frames()

    def read(self):
        c = self.pipe.wait_for_frames().get_color_frame()
        return np.asanyarray(c.get_data()).copy() if c else None

    def close(self):
        self.pipe.stop()


class VLM:
    def __init__(self, no_split):
        self.dev = "cuda" if torch.cuda.is_available() else "cpu"
        self.dtype = torch.bfloat16 if self.dev == "cuda" else torch.float32
        self.proc = AutoProcessor.from_pretrained(MODEL_ID)
        if no_split:
            self.proc.image_processor.do_image_splitting = False
        self.model = AutoModelForImageTextToText.from_pretrained(MODEL_ID, dtype=self.dtype).to(self.dev).eval()
        msgs = [{"role": "user", "content": [{"type": "image"}, {"type": "text", "text": PROMPT}]}]
        self.prompt = self.proc.apply_chat_template(msgs, add_generation_prompt=True, tokenize=False)

    def _enc(self, text, img):
        return self.proc(text=[text], images=[[img]], return_tensors="pt").to(self.dev, dtype=self.dtype)

    @torch.inference_mode()
    def classify(self, img):
        """softmax over summed log-probs of each label continuation"""
        n_prompt = self._enc(self.prompt, img)["input_ids"].shape[1]
        scores = []
        for lab in LABELS:
            enc = self._enc(self.prompt + " " + lab, img)
            logp = torch.log_softmax(self.model(**enc).logits[0, :-1].float(), -1)
            tgt = enc["input_ids"][0, 1:]
            scores.append(float(logp.gather(-1, tgt[:, None])[:, 0][n_prompt - 1:].sum()))
        p = torch.softmax(torch.tensor(scores), 0).tolist()
        return {lab: round(v, 4) for lab, v in zip(LABELS, p)}


def summarize(trials):
    scored = [t for t in trials if t["gt"]]
    conf = {g: Counter() for g in LABELS}
    for t in scored:
        conf[t["gt"]][t["pred"]] += 1
    per = {g: {"n": sum(conf[g].values()),
               "correct": conf[g][g],
               "acc": round(conf[g][g] / sum(conf[g].values()), 3) if conf[g] else None} for g in LABELS}
    n = len(scored)
    return {"n_scored": n,
            "accuracy": round(sum(t["correct"] for t in scored) / n, 3) if n else None,
            "per_class": per,
            "confusion": {g: {p: conf[g][p] for p in LABELS} for g in LABELS},
            "latency_ms_mean": round(float(np.mean([t["latency_ms"] for t in trials])), 1) if trials else None}


def print_summary(s):
    print("\n==== summary (rows = GT, cols = pred) ====")
    w = 15
    print("GT \\ pred".ljust(w) + "".join(l[:12].ljust(w) for l in LABELS) + "acc")
    for g in LABELS:
        row = s["confusion"][g]
        acc = s["per_class"][g]["acc"]
        print(g.ljust(w) + "".join(str(row[p]).ljust(w) for p in LABELS) + (f"{acc:.2f}" if acc is not None else "-"))
    print(f"overall accuracy: {s['accuracy']}  (n={s['n_scored']}),  mean latency {s['latency_ms_mean']} ms")


def text(img, s, org, scale=0.6, color=(0, 255, 0), th=1):
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), th + 3, cv2.LINE_AA)
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, th, cv2.LINE_AA)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--interval", type=float, default=1.0, help="seconds between inferences")
    ap.add_argument("--settle", type=float, default=2.0, help="wait after a GT key before scoring")
    ap.add_argument("--per-class", type=int, default=10, help="auto-pause after N scored trials per GT set")
    ap.add_argument("--no-split", action="store_true", help="disable image splitting (faster)")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--note", default="", help="e.g. 'desk, room light, ~30cm'")
    ap.add_argument("--out", default="results/vlm_check")
    args = ap.parse_args()

    t0 = time.time()
    vlm = VLM(args.no_split)
    print(f"[load] {MODEL_ID} {vlm.dev} {vlm.dtype} {time.time() - t0:.1f}s"
          + (f", VRAM {torch.cuda.memory_allocated() / 2**30:.2f} GiB" if vlm.dev == "cuda" else ""))
    cam = Cam(args.width, args.height, args.fps)
    print("[cam]", cam.info)

    sid = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    out = Path(args.out) / sid
    (out / "frames").mkdir(parents=True, exist_ok=True)
    flog = open(out / "trials.jsonl", "w")
    meta = {"session": sid, "mode": "practice", "model": MODEL_ID, "prompt": PROMPT, "labels": LABELS,
            "no_split": args.no_split, "res": [args.width, args.height, args.fps], "input": "full frame",
            "cam": cam.info, "note": args.note}
    print("[keys] 1 can  2 plastic bottle  3 paper  4 nothing  0 no-GT  space pause  q quit")

    trials, gt, paused, settle_until, last_inf = [], None, False, 0.0, 0.0
    cur_count, last = 0, None
    try:
        while True:
            frame = cam.read()
            if frame is None:
                continue
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key in KEYS:
                gt, cur_count, paused = KEYS[key], 0, False
                settle_until = time.time() + args.settle
            elif key == ord(" "):
                paused = not paused

            now = time.time()
            if now - last_inf >= args.interval:
                t1 = time.time()
                probs = vlm.classify(Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)))
                pred = max(probs, key=probs.get)
                lat = round((time.time() - t1) * 1000)
                last_inf = time.time()
                scoring = gt is not None and not paused and now >= settle_until
                last = {"pred": pred, "p": probs[pred], "probs": probs, "scored": scoring}
                if scoring:
                    tid = len(trials) + 1
                    fn = f"{tid:04d}_{gt.replace(' ', '_')}.jpg"
                    cv2.imwrite(str(out / "frames" / fn), frame)
                    rec = {"trial": tid, "ts": dt.datetime.now().isoformat(timespec="milliseconds"),
                           "gt": gt, "pred": pred, "correct": pred == gt, "probs": probs,
                           "latency_ms": lat, "frame": fn}
                    trials.append(rec)
                    flog.write(json.dumps(rec, ensure_ascii=False) + "\n")
                    flog.flush()
                    print(f"#{tid:03d} gt={gt:<15} pred={pred:<15} p={probs[pred]:.2f} "
                          f"{'O' if rec['correct'] else 'X'}  {lat} ms")
                    cur_count += 1
                    if cur_count >= args.per_class:
                        paused = True
                        print(f"[done] {gt}: {args.per_class} trials -> change object and press 1-4")

            # ---- HUD ----
            vis = frame.copy()
            if last:
                ok = None if not gt else last["pred"] == gt
                col = (0, 255, 0) if ok in (None, True) else (0, 0, 255)
                text(vis, f"{last['pred']} {last['p']:.2f}", (12, 48), 1.3, col, 2)
                text(vis, "  ".join(f"{k[:6]} {v:.2f}" for k, v in last["probs"].items()), (12, 80), 0.5)
            if paused:
                state = "PAUSED"
            elif gt is None:
                state = "no GT (display only)"
            elif now < settle_until:
                state = f"settling {settle_until - now:.1f}s"
            else:
                state = f"scoring {cur_count}/{args.per_class}"
            text(vis, f"GT: {gt or '-'}   {state}", (12, vis.shape[0] - 40), 0.6, (0, 255, 255))
            sc = [t for t in trials if t["gt"]]
            acc = f"{sum(t['correct'] for t in sc) / len(sc):.2f}" if sc else "-"
            text(vis, f"acc {acc} (n={len(sc)})   1 can 2 pet 3 paper 4 nothing 0 off  space pause  q quit",
                 (12, vis.shape[0] - 14), 0.45, (255, 255, 255))
            cv2.imshow("SmolVLM2 check (D435)", vis)
    finally:
        cam.close()
        flog.close()
        cv2.destroyAllWindows()
        s = summarize(trials)
        json.dump({**meta, **s}, open(out / "summary.json", "w"), ensure_ascii=False, indent=2)
        print_summary(s)
        print(f"[saved] {out}")


if __name__ == "__main__":
    main()
