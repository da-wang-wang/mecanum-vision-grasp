"""Build the single-class claw-tip dataset and grouped train/val/test split.

Evidence-based label mapping (checked against the original photos):
  original label 0 -> golden contact pad on each gripper finger  => KEEP, remap to 0 "claw_tip"
  original label 1 -> red cube                                   => DROP for claw-only training
One degenerate class-0 box (w=0.000988, h=0.000000 in set_03_09) is discarded.

Frames come from 7 bursts. Consecutive burst frames are near-duplicates, so the
split is by burst, not random by image. set_02_06 was never transferred by the
old receiver and is absent from both the annotation ZIP and the photos.
"""
from __future__ import annotations
import collections
import hashlib
import json
import os
import shutil
import sys
import zipfile
from pathlib import Path

sys.stdout.reconfigure(encoding="utf-8")
ROOT = Path(__file__).resolve().parent
# Public-repository version: personal paths are supplied through environment variables.
# Put your exported YOLO label zip and the matching raw JPEGs anywhere, then set these.
ZIP = Path(os.environ.get("CLAW_LABEL_ZIP", ROOT / "private_data" / "labels.zip"))
IMAGES = Path(os.environ.get("CLAW_RAW_IMAGES", ROOT / "private_data" / "images"))
DATASET = ROOT / "dataset"
SPLIT_BY_GROUP = {"set_02":"train", "set_03":"train", "set_04":"train", "set_05":"train", "set_06":"train", "set_07":"val", "set_08":"test"}
MIN_SIDE = 0.003


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def main():
    for sub in ("images/train", "images/val", "images/test", "labels/train", "labels/val", "labels/test"):
        (DATASET / sub).mkdir(parents=True, exist_ok=True)
    rows = []
    dropped = []
    stats = collections.Counter()
    with zipfile.ZipFile(ZIP) as z:
        names = sorted(Path(i.filename).name for i in z.infolist() if i.filename.endswith(".txt"))
        for label_name in names:
            stem = Path(label_name).stem
            group = stem[:6]
            if group not in SPLIT_BY_GROUP:
                raise ValueError("unknown burst: " + stem)
            split = SPLIT_BY_GROUP[group]
            src_img = IMAGES / (stem + ".jpg")
            if not src_img.is_file():
                raise FileNotFoundError(src_img)
            out_lines = []
            for raw in z.read(label_name).decode("utf-8").splitlines():
                p = raw.split()
                if not p:
                    continue
                cls_orig = int(float(p[0]))
                x, y, w, h = map(float, p[1:5])
                if w <= 0 or h <= 0 or not (0 <= x <= 1 and 0 <= y <= 1 and 0 < w <= 1 and 0 < h <= 1):
                    dropped.append({"file": stem, "raw": raw, "reason": "invalid geometry"})
                    continue
                if w < MIN_SIDE or h < MIN_SIDE:
                    dropped.append({"file": stem, "raw": raw, "reason": "degenerate sliver"})
                    continue
                if cls_orig == 1:
                    stats["ignored_red_cube_boxes"] += 1
                    continue
                if cls_orig != 0:
                    raise ValueError((stem, raw))
                # remap KEEP class 0 to single-class index 0
                out_lines.append("0 %.6f %.6f %.6f %.6f" % (x, y, w, h))
                stats["claw_boxes"] += 1
            if len(out_lines) != 2:
                raise ValueError("expected exactly 2 valid claw-tip boxes in %s, got %d" % (stem, len(out_lines)))
            dst_img = DATASET / "images" / split / (stem + ".jpg")
            dst_lbl = DATASET / "labels" / split / (stem + ".txt")
            shutil.copy2(src_img, dst_img)
            dst_lbl.write_text("\n".join(out_lines) + "\n", encoding="ascii", newline="\n")
            stats["images_" + split] += 1
            rows.append({"name": stem, "group": group, "split": split, "claw_boxes": len(out_lines),
                         "ignored_red_boxes": sum(1 for r in z.read(label_name).decode().splitlines() if r.strip() and int(float(r.split()[0])) == 1),
                         "image_sha256": sha256(dst_img)})
    # one duplicate class-0 sliver removed; original class-1 boxes intentionally excluded
    yaml = "path: %s\n" % DATASET.as_posix()
    yaml += "train: images/train\nval: images/val\ntest: images/test\n"
    yaml += "nc: 1\nnames:\n  0: claw_tip\n"
    (ROOT / "claw.yaml").write_text(yaml, encoding="utf-8", newline="\n")
    summary = {"source_zip": str(ZIP), "source_zip_sha256": sha256(ZIP), "source_images": str(IMAGES),
               "label_mapping": {"original_0": "claw_tip (golden round pad on each gripper finger; remapped to 0)", "original_1": "red_cube (excluded from claw-only dataset)"},
               "split_by_burst": SPLIT_BY_GROUP, "counts": dict(stats),
               "groups": {g: sum(1 for r in rows if r["group"] == g) for g in sorted(SPLIT_BY_GROUP)},
               "dropped": dropped, "images": rows,
               "notes": ["Near-duplicate frames from a burst stay in one split to avoid leakage.", "set_02_06 is absent from both source photos and annotation ZIP."]}
    (ROOT / "dataset_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({k: summary[k] for k in ("label_mapping", "counts", "groups", "dropped")}, ensure_ascii=False, indent=2))
    print("YAML:", ROOT / "claw.yaml")


if __name__ == "__main__":
    main()
