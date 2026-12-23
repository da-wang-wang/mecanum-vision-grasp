"""Train a one-class YOLOv8n claw-tip detector on the 49-image training burst split.

First trial uses CPU because this offline sandbox installed CPU-only PyTorch.
Only source photos/labels are read from the prepared dataset; outputs go to runs/.
"""
from __future__ import annotations
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parent
os.environ.setdefault("YOLO_CONFIG_DIR", str(ROOT / "ultralytics_config"))
os.environ.setdefault("WANDB_MODE", "disabled")
os.environ.setdefault("WANDB_DISABLED", "true")

from ultralytics import YOLO
import torch


def main():
    print("torch", torch.__version__, "cuda available", torch.cuda.is_available(), flush=True)
    # Local official COCO-pretrained checkpoint (same SHA256 as D:\CanMV\demo\yolov8n.pt).
    # Downloaded yolo11n weights were unavailable from this network; YOLOv8n is also
    # directly supported by the user's K230 YOLO-KModel-Converter and CanMV examples.
    model = YOLO(str(ROOT / "yolov8n.pt"))
    results = model.train(
        data=str(ROOT / "claw.yaml"),
        epochs=80,
        patience=20,
        imgsz=640,
        batch=16,
        device="cpu",
        workers=4,
        cache="ram",
        seed=42,
        deterministic=True,
        optimizer="auto",
        pretrained=True,
        project=str(ROOT / "runs"),
        name="yolov8n_claw",
        exist_ok=True,
        plots=True,
        save=True,
        val=True,
        verbose=True,
    )
    print("TRAIN_RETURN", type(results).__name__, flush=True)
    print("RUN_DIR", str(ROOT / "runs" / "yolov8n_claw"), flush=True)


if __name__ == "__main__":
    main()
