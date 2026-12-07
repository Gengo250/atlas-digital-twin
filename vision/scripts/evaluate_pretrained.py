#!/usr/bin/env python3
"""Experiment A of the model comparison: the original pretrained YOLO26n (COCO, ``weights/yolo26n.pt``) on the same
reserved test splits as the fine-tuned models, restricted to the classes it supports.

Class compatibility: of the ATLAS classes (person, forklift, amr, pallet, box, cone) only ``person`` exists in COCO
(index 0 in both). forklift, amr, pallet, box and cone are not COCO classes: the original model cannot detect them and
is not scored on them (reported as unsupported, not as zero). Predictions are restricted to COCO class 0
(``classes=[0]``), so other COCO classes never count as false positives of an ATLAS class.

    .venv/bin/python scripts/evaluate_pretrained.py --data configs/dataset_fixed_b2.yaml --imgsz 960 --tag fixed
    .venv/bin/python scripts/evaluate_pretrained.py --data configs/dataset.yaml --imgsz 640 --tag onboard

Writes ``runs/pretrained/reports/test_evaluation_<tag>_<device>.json``. The test split is used for reporting only:
nothing is selected or tuned on it.
"""
import argparse
import json
import sys
import time
from pathlib import Path

VISION = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(VISION))
from atlas_vision.classes import names as class_names  # noqa: E402

COMPATIBLE = {'person': 0}           # ATLAS class → COCO index


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--weights', default=str(VISION/'weights/yolo26n.pt'))
    p.add_argument('--data', default=str(VISION/'configs/dataset.yaml'))
    p.add_argument('--imgsz', type=int, default=640)
    p.add_argument('--tag', required=True)
    p.add_argument('--device', default=None)
    a = p.parse_args()
    from ultralytics import YOLO
    import torch
    device = a.device or ('cuda:0' if torch.cuda.is_available() else 'cpu')
    model = YOLO(a.weights)
    assert model.names[0] == 'person', model.names[0]
    ours = class_names()
    out_dir = VISION/'runs/pretrained/reports'
    out_dir.mkdir(parents=True, exist_ok=True)
    started = time.time()
    metrics = model.val(data=str(VISION/a.data) if not Path(a.data).is_absolute() else a.data, split='test', imgsz=a.imgsz, batch=8,
                        device=device, classes=[0], plots=False, verbose=False, project=str(out_dir.parent), name=f'val_{a.tag}', exist_ok=True)
    box = metrics.box
    idx = list(metrics.ap_class_index)
    per_class = {}
    for name, coco in COMPATIBLE.items():
        if coco in idx:
            i = idx.index(coco)
            per_class[name] = {'precision': round(float(box.p[i]), 4), 'recall': round(float(box.r[i]), 4),
                               'map50': round(float(box.ap50[i]), 4), 'map50_95': round(float(box.ap[i]), 4)}
    report = {'experiment': 'A (original pretrained YOLO26n, COCO)', 'weights': a.weights, 'data': a.data, 'imgsz': a.imgsz,
              'device': device, 'split': 'test', 'compatible_classes': per_class,
              'unsupported_classes': [c for c in ours if c not in COMPATIBLE],
              'note': 'only classes present in COCO are scored; the others cannot be detected by the original model',
              'seconds': round(time.time()-started, 1)}
    path = out_dir/f'test_evaluation_{a.tag}_{"cuda" if device.startswith("cuda") else "cpu"}.json'
    path.write_text(json.dumps(report, indent=1))
    print(json.dumps(report, indent=1))


if __name__ == '__main__':
    main()
