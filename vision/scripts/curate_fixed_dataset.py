#!/usr/bin/env python3
"""Curate a fixed-camera dataset against duplicates and split leakage (Experiment B2 input).

    .venv/bin/python scripts/curate_fixed_dataset.py --data data/synthetic_fixed --output data/fixed_curated

A fixed camera renders the same static background in every session, so the raw generation contains
(a) byte-identical frames (nothing dynamic in view) and (b) frames whose labelled objects are only static scene
items at identical boxes in several sessions. Both would leak between splits. Policy (deterministic):
  1. exact duplicates (SHA-256 of the JPEG) keep one copy, preferring train > val > test, so a test frame
     equal to a training frame is removed from test;
  2. a val/test frame whose labelled layout (camera, classes, boxes rounded to 2 % of the image) equals the
     layout of a frame kept in an earlier split (train, then val) is removed;
  3. empty frames are capped at ``--max-empty`` of each split.
The output links images/labels to the source files (no copies), writes a filtered frames.jsonl and records the
curation (counts removed per rule and split) in generation.json under ``curation``.
"""
import argparse
import collections
import hashlib
import json
import os
import random
from pathlib import Path

PRIORITY = {'train': 0, 'val': 1, 'test': 2}


def layout(data, r):
    lines = [ln.split() for ln in (data/r['label']).read_text().splitlines() if ln.strip()]
    return (r.get('camera_id'), tuple(sorted((int(p[0]),)+tuple(round(float(v)/.02) for v in p[1:]) for p in lines)))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--data', default='data/synthetic_fixed')
    p.add_argument('--output', default='data/fixed_curated')
    p.add_argument('--max-empty', type=float, default=.2)
    p.add_argument('--seed', type=int, default=11)
    a = p.parse_args()
    data, out = Path(a.data).resolve(), Path(a.output)
    records = [json.loads(x) for x in (data/'metadata/frames.jsonl').read_text().splitlines() if x.strip()]
    records.sort(key=lambda r: (PRIORITY[r['split']], r['image']))
    removed = collections.Counter()
    seen_hash, train_layouts, kept = set(), set(), []
    for r in records:
        digest = hashlib.sha256((data/r['image']).read_bytes()).hexdigest()
        if digest in seen_hash:
            removed[f'exact_duplicate:{r["split"]}'] += 1
            continue
        seen_hash.add(digest)
        lay = layout(data, r)
        if lay[1]:
            earlier = {sp for sp, l in train_layouts if l == lay and sp != r['split']}
            if earlier:
                removed[f'layout_in_{min(earlier, key=PRIORITY.get)}:{r["split"]}'] += 1
                continue
            train_layouts.add((r['split'], lay))
        kept.append(r)
    rng = random.Random(a.seed)
    final = []
    for split in PRIORITY:
        rows = [r for r in kept if r['split'] == split]
        empty = [r for r in rows if not r['objects']]
        full = [r for r in rows if r['objects']]
        cap = int(a.max_empty*len(full)/(1-a.max_empty)) if a.max_empty < 1 else len(empty)
        rng.shuffle(empty)
        removed[f'empty_cap:{split}'] += max(0, len(empty)-cap)
        final += full+empty[:cap]
    for sub in ('images', 'labels'):
        for split in PRIORITY:
            (out/sub/split).mkdir(parents=True, exist_ok=True)
    (out/'metadata').mkdir(parents=True, exist_ok=True)
    for r in final:
        for key in ('image', 'label'):
            target = out/r[key]
            if target.is_symlink() or target.exists():
                target.unlink()
            os.symlink(data/r[key], target)
    final.sort(key=lambda r: r['image'])
    (out/'metadata/frames.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in final))
    generation = json.loads((data/'metadata/generation.json').read_text())
    counts = collections.Counter(r['split'] for r in final)
    generation['frames'] = len(final)
    generation['curation'] = {'source': str(data), 'removed': dict(sorted(removed.items())), 'kept': dict(counts),
                              'policy': 'exact duplicates (train>val>test), val/test layouts present in train, empty cap',
                              'max_empty': a.max_empty, 'seed': a.seed}
    (out/'metadata/generation.json').write_text(json.dumps(generation, indent=1))
    if (data/'metadata/events.json').exists():
        (out/'metadata/events.json').write_text((data/'metadata/events.json').read_text())
    print(json.dumps(generation['curation'], indent=1))


if __name__ == '__main__':
    main()
