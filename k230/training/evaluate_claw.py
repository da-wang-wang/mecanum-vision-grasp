"""Evaluate the trained claw-tip detector on held-out bursts and make review sheets.

The test set (set_08, 10 frames) was never used for training or model selection.
The validation set (set_07) was used to pick best.pt. Both are whole bursts, so
near-duplicate frames do not leak across splits.
"""
from __future__ import annotations
import csv
import json
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
os.environ.setdefault("YOLO_CONFIG_DIR", str(ROOT / "ultralytics_config"))
os.environ.setdefault("WANDB_MODE", "disabled")
import numpy as np
import torch
from PIL import Image, ImageDraw, ImageFont
from ultralytics import YOLO
from ultralytics.utils import LOGGER

WEIGHTS = ROOT / "claw_yolov8n_best.pt"
EVAL = ROOT / "evaluation"
DATASET = ROOT / "dataset"
FONT_PATH = os.environ.get("CLAW_FONT", r"C:\Windows\Fonts\arial.ttf")


def iou_xyxy(a, b):
    x1 = max(a[0], b[0]); y1 = max(a[1], b[1]); x2 = min(a[2], b[2]); y2 = min(a[3], b[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    ua = (a[2]-a[0])*(a[3]-a[1]) + (b[2]-b[0])*(b[3]-b[1]) - inter
    return inter / ua if ua > 0 else 0.0


def gt_xyxy(stem, split):
    out = []
    for line in (DATASET / "labels" / split / (stem + ".txt")).read_text().splitlines():
        c, x, y, w, h = line.split()
        out.append([(float(x)-float(w)/2)*800, (float(y)-float(h)/2)*480,
                    (float(x)+float(w)/2)*800, (float(y)+float(h)/2)*480])
    return out


def match(preds, gts, threshold=0.5):
    """Greedy one-to-one matching, predictions already sorted by confidence."""
    used = set(); matches = []
    for pi, p in enumerate(preds):
        best_j, best_iou = None, threshold
        for j, g in enumerate(gts):
            if j in used: continue
            v = iou_xyxy(p["xyxy"], g)
            if v >= best_iou:
                best_j, best_iou = j, v
        if best_j is not None:
            used.add(best_j); matches.append((pi, best_j, best_iou))
    tp = len(matches)
    fp = len(preds) - tp
    fn = len(gts) - tp
    return tp, fp, fn, matches


def sheet(stem, split, result, path, conf_thr=0.25):
    img = Image.open(DATASET / "images" / split / (stem + ".jpg")).convert("RGB")
    d = ImageDraw.Draw(img); font = ImageFont.truetype(FONT_PATH, 15)
    gts = gt_xyxy(stem, split)
    for j, g in enumerate(gts):
        d.rectangle(g, outline=(255, 170, 0), width=2)
        d.text((g[0]+2, max(0, g[1]-18)), "GT claw %d" % (j+1), fill=(255, 190, 0), font=font)
    for box, conf in zip(result.boxes.xyxy.cpu().numpy(), result.boxes.conf.cpu().numpy()):
        if conf < conf_thr: continue
        d.rectangle([float(v) for v in box], outline=(0, 255, 255), width=2)
        d.text((float(box[0])+2, min(458, float(box[3])+2)), "pred %.2f" % float(conf), fill=(0, 255, 255), font=font)
    img.save(path, quality=92)


def main():
    EVAL.mkdir(exist_ok=True)
    model = YOLO(str(WEIGHTS))
    report = {"weights": str(WEIGHTS), "imgsz": 640, "classes": {0: "claw_tip"}, "evaluation": {}}
    for split in ("val", "test"):
        val = model.val(data=str(ROOT / "claw.yaml"), split=split, imgsz=640, batch=8,
                        conf=0.001, iou=0.6, device="cpu", workers=0, plots=True,
                        project=str(EVAL), name="val_" + split, exist_ok=True, verbose=False)
        report["evaluation"][split] = {"box_map50": float(val.box.map50), "box_map50_95": float(val.box.map),
                                       "precision": float(val.box.mp), "recall": float(val.box.mr)}
    # Predictions for custom operating-point statistics and visual review.
    for split in ("val", "test"):
        stems = sorted(p.stem for p in (DATASET / "images" / split).glob("*.jpg"))
        all_preds = []
        for stem in stems:
            res = model.predict(str(DATASET / "images" / split / (stem + ".jpg")), imgsz=640,
                                conf=0.01, iou=0.7, device="cpu", verbose=False, max_det=20)[0]
            confs = res.boxes.conf.cpu().numpy(); boxes = res.boxes.xyxy.cpu().numpy()
            order = np.argsort(-confs)
            preds = [{"xyxy": [float(v) for v in boxes[i]], "conf": float(confs[i])} for i in order]
            # raw artifact boxes are class0 only (nc=1), but keep the defensive check
            cls_ids = res.boxes.cls.cpu().numpy()
            assert all(int(c) == 0 for c in cls_ids), cls_ids
            all_preds.append({"name": stem, "preds": preds, "gt": gt_xyxy(stem, split)})
            if split == "test":
                sheet(stem, split, res, EVAL / ("pred_" + stem + ".jpg"), conf_thr=0.25)
        op = {}
        for thr in (0.10, 0.25, 0.50, 0.70):
            TP = FP = FN = 0; per_img = []
            for item in all_preds:
                ps = [p for p in item["preds"] if p["conf"] >= thr]
                tp, fp, fn, _ = match(ps, item["gt"], 0.5)
                TP += tp; FP += fp; FN += fn
                per_img.append({"name": item["name"], "tp": tp, "fp": fp, "fn": fn,
                                "confs": [round(p["conf"], 4) for p in ps]})
            precision = TP/(TP+FP) if TP+FP else 0.0
            recall = TP/(TP+FN) if TP+FN else 0.0
            f1 = 2*precision*recall/(precision+recall) if precision+recall else 0.0
            op[str(thr)] = {"tp": TP, "fp": FP, "fn": FN, "precision": precision, "recall": recall, "f1": f1, "per_image": per_img}
        report["evaluation"][split]["operating_points"] = op
    # Save raw predictions and report.
    (EVAL / "metrics.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
