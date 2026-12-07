#!/usr/bin/env python3
"""Real-data tooling for Experiment C (synthetic + local real data). Three steps, no network service involved:

1. capture: frames from a physical camera (USB index, file or stream URL) into a capture session

    .venv/bin/python scripts/real_dataset.py capture --source 0 --source-id cam_a --session 2027-01-10_dock_am \\
        --every 1.0 --count 600

   Writes data/real/sessions/<session>/images/<source>_<seq>.jpg and manifest.jsonl (source id, capture time,
   size, SHA-256, active calibration version from vision/calibrations/<source>/). Stream credentials never reach
   the manifest: the URL is stored without its user information.

2. import: annotations made in an external tool (CVAT / Label Studio "YOLO 1.1" export: one .txt per image and
   obj.names or classes.txt) for one session

    .venv/bin/python scripts/real_dataset.py import --session 2027-01-10_dock_am --labels exports/dock_am \\
        [--map 'pessoa=person,empilhadeira=forklift'] [--annotator NAME]

   Every exported class name must map to an ATLAS class (configs/dataset.yaml) or be listed in --ignore; an image
   without a label file is "not annotated" and excluded (an empty label file is an annotated image with nothing in
   it). Coordinates are checked (normalised, inside the image, positive size); one error rejects the import.

3. build: the Experiment C dataset, split by session (frames of one session never fall in two splits)

    .venv/bin/python scripts/real_dataset.py build --val 2027-01-10_dock_am --test 2027-01-12_dock_pm

   Writes data/real/dataset/images|labels/{train,val,test} (links to the sessions) and configs/dataset_real.yaml:
   train = synthetic onboard + curated fixed + real train sessions; val = real val sessions (model selection);
   test = real test sessions (reporting only, never selection). Refuses a session in two splits, an exact
   duplicate image across splits, or an empty val/test split. Report: data/real/dataset/report.json.

Experiment C is then trained with scripts/train.py (data: configs/dataset_real.yaml) and compared with A and B on
the real test split, on the classes the three models share. Until real data exists, C is BLOCKED.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
import sys
import time
import urllib.parse
from pathlib import Path

VISION = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(VISION))
from atlas_vision.classes import names as class_names  # noqa: E402

REAL = VISION/'data/real'


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def redacted(source):
    """A stream URL without user information (passwords never reach a manifest or a log)."""
    parsed = urllib.parse.urlsplit(str(source))
    if parsed.scheme and parsed.netloc and '@' in parsed.netloc:
        return urllib.parse.urlunsplit(parsed._replace(netloc=parsed.netloc.rsplit('@', 1)[1]))
    return str(source)


def active_calibration(source_id, root=VISION/'calibrations'):
    pointer = Path(root)/source_id/'active.json'
    return json.loads(pointer.read_text())['version'] if pointer.is_file() else None


def session_dir(root, session):
    if not session or '/' in session or session.startswith('.'):
        raise SystemExit(f'invalid session name {session!r}')
    return Path(root)/'sessions'/session


# ---------------------------------------------------------------- capture
def capture(a):
    import cv2
    src = int(a.source) if str(a.source).isdigit() else a.source
    cap = cv2.VideoCapture(src)
    if not cap.isOpened():
        raise SystemExit(f'cannot open source {redacted(a.source)}')
    out = session_dir(a.root, a.session)
    (out/'images').mkdir(parents=True, exist_ok=True)
    calibration = active_calibration(a.source_id, a.calibrations)
    manifest = (out/'manifest.jsonl').open('a')
    saved, last = 0, -1e9
    try:
        while saved < a.count:
            ok, frame = cap.read()
            if not ok:
                break
            now = time.time()
            if now-last < a.every:
                continue
            last = now
            path = out/'images'/f'{a.source_id}_{saved:06d}.jpg'
            cv2.imwrite(str(path), frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
            manifest.write(json.dumps({'image': path.name, 'source_id': a.source_id, 'source': redacted(a.source),
                                       'captured_at': datetime.fromtimestamp(now, timezone.utc).isoformat(),
                                       'width': frame.shape[1], 'height': frame.shape[0], 'sha256': sha256(path),
                                       'calibration_version': calibration})+'\n')
            saved += 1
    finally:
        manifest.close()
        cap.release()
    print(json.dumps({'session': a.session, 'saved': saved, 'calibration_version': calibration}))
    return 0 if saved else 1


# ---------------------------------------------------------------- import
def parse_map(text):
    out = {}
    for item in filter(None, (text or '').split(',')):
        k, _, v = item.partition('=')
        out[k.strip()] = v.strip()
    return out


def exported_names(labels):
    for name in ('obj.names', 'classes.txt'):
        if (labels/name).is_file():
            return [ln.strip() for ln in (labels/name).read_text().splitlines() if ln.strip()]
    raise SystemExit(f'{labels}: no obj.names or classes.txt (class list of the export)')


def import_labels(a):
    out = session_dir(a.root, a.session)
    images = sorted((out/'images').glob('*.jpg'))
    if not images:
        raise SystemExit(f'session {a.session}: no images')
    labels, ours = Path(a.labels), class_names()
    mapping, ignore = parse_map(a.map), set(filter(None, (a.ignore or '').split(',')))
    exported = exported_names(labels)
    to_ours, errors = {}, []
    for i, name in enumerate(exported):
        target = mapping.get(name, name)
        if name in ignore:
            to_ours[i] = None
        elif target in ours:
            to_ours[i] = ours.index(target)
        else:
            errors.append(f'class {name!r} maps to no ATLAS class ({", ".join(ours)}); use --map or --ignore')
    found = {p.stem: p for p in labels.rglob('*.txt') if p.name not in ('classes.txt',)}
    converted, counts, annotated = {}, {c: 0 for c in ours}, 0
    for image in images:
        src = found.get(image.stem)
        if src is None:
            continue
        annotated += 1
        rows = []
        for n, line in enumerate(src.read_text().splitlines(), 1):
            parts = line.split()
            if not parts:
                continue
            where = f'{src.name}:{n}'
            if len(parts) != 5:
                errors.append(f'{where}: expected "class cx cy w h"')
                continue
            try:
                cls, (cx, cy, w, h) = int(parts[0]), map(float, parts[1:])
            except ValueError:
                errors.append(f'{where}: not numeric')
                continue
            if cls not in to_ours:
                errors.append(f'{where}: class index {cls} not in the export class list')
                continue
            if not (w > 0 and h > 0 and cx-w/2 >= -1e-6 and cy-h/2 >= -1e-6 and cx+w/2 <= 1+1e-6 and cy+h/2 <= 1+1e-6):
                errors.append(f'{where}: box outside the image or empty')
                continue
            if to_ours[cls] is None:
                continue
            rows.append(f'{to_ours[cls]} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}')
            counts[ours[to_ours[cls]]] += 1
        converted[image.stem] = rows
    if errors:
        print('\n'.join(errors[:50]), file=sys.stderr)
        raise SystemExit(f'import refused: {len(errors)} error(s); nothing written')
    if not converted:
        raise SystemExit('no label file matches an image of the session')
    target = out/'labels'
    target.mkdir(exist_ok=True)
    for stem, rows in converted.items():
        (target/f'{stem}.txt').write_text('\n'.join(rows)+('\n' if rows else ''))
    record = {'imported_at': datetime.now(timezone.utc).isoformat(), 'export': str(labels), 'export_classes': exported,
              'mapping': {exported[i]: (ours[c] if c is not None else None) for i, c in to_ours.items()},
              'annotator': a.annotator, 'images': len(images), 'annotated': annotated, 'instances': counts}
    (out/'annotations.json').write_text(json.dumps(record, indent=1))
    print(json.dumps(record, indent=1))
    return 0


# ---------------------------------------------------------------- build
def session_items(root, session):
    d = session_dir(root, session)
    if not (d/'labels').is_dir():
        raise SystemExit(f'session {session}: not imported (no labels)')
    return [(d/'images'/f'{p.stem}.jpg', p) for p in sorted((d/'labels').glob('*.txt')) if (d/'images'/f'{p.stem}.jpg').is_file()]


def build(a):
    root = Path(a.root)
    sessions = sorted(p.name for p in (root/'sessions').iterdir() if p.is_dir()) if (root/'sessions').is_dir() else []
    val, test = set(a.val or []), set(a.test or [])
    if val & test:
        raise SystemExit(f'sessions in both val and test: {sorted(val & test)}')
    unknown = (val | test)-set(sessions)
    if unknown:
        raise SystemExit(f'unknown sessions: {sorted(unknown)}')
    if not val or not test:
        raise SystemExit('state at least one --val and one --test session (selection and reporting need real data)')
    split_of = {s: 'val' if s in val else 'test' if s in test else 'train' for s in sessions}
    out = Path(a.output or root/'dataset')
    seen, report = {}, {'splits': {k: {'sessions': [], 'images': 0, 'instances': {}} for k in ('train', 'val', 'test')}}
    plan = []
    for s in sessions:
        items = session_items(root, s)
        if not items:
            continue
        split = split_of[s]
        report['splits'][split]['sessions'].append(s)
        for image, label in items:
            digest = sha256(image)
            if digest in seen and seen[digest][0] != split:
                raise SystemExit(f'duplicate image across splits: {image} and {seen[digest][1]}')
            seen[digest] = (split, image)
            plan.append((split, s, image, label))
    names = class_names()
    for split, s, image, label in plan:
        report['splits'][split]['images'] += 1
        for line in label.read_text().splitlines():
            if line.strip():
                c = names[int(line.split()[0])]
                report['splits'][split]['instances'][c] = report['splits'][split]['instances'].get(c, 0)+1
    for k in ('val', 'test'):
        if not report['splits'][k]['images']:
            raise SystemExit(f'{k} split is empty')
    for split, s, image, label in plan:
        for kind, src in (('images', image), ('labels', label)):
            dst = out/kind/split/f'{s}__{src.name}'
            dst.parent.mkdir(parents=True, exist_ok=True)
            if dst.is_symlink() or dst.exists():
                dst.unlink()
            os.symlink(os.path.relpath(src, dst.parent), dst)
    report.update(built_at=datetime.now(timezone.utc).isoformat(), output=str(out))
    (out/'report.json').write_text(json.dumps(report, indent=1))
    yaml_path = Path(a.config)
    rel = os.path.relpath(out, VISION/'data')
    train = ['../fixed_curated/images/train', '../synthetic/images/train'] + (['images/train'] if report['splits']['train']['images'] else [])
    yaml_path.write_text(
        '# Experiment C (Phase 13): synthetic + local real data, generated by scripts/real_dataset.py build.\n'
        '# Split by capture session; val (real) selects the model, test (real) is for reporting only.\n'
        f'path: data/{rel}\ntrain: [{", ".join(train)}]\nval: images/val\ntest: images/test\nnames:\n'
        + ''.join(f'  {i}: {n}\n' for i, n in enumerate(names)))
    print(json.dumps(report, indent=1))
    return 0


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--root', default=str(REAL))
    sub = p.add_subparsers(dest='cmd', required=True)
    c = sub.add_parser('capture')
    c.add_argument('--source', required=True)
    c.add_argument('--source-id', required=True)
    c.add_argument('--session', required=True)
    c.add_argument('--every', type=float, default=1.0, help='seconds between saved frames')
    c.add_argument('--count', type=int, default=300)
    c.add_argument('--calibrations', default=str(VISION/'calibrations'))
    i = sub.add_parser('import')
    i.add_argument('--session', required=True)
    i.add_argument('--labels', required=True)
    i.add_argument('--map', default='')
    i.add_argument('--ignore', default='')
    i.add_argument('--annotator', default=None)
    b = sub.add_parser('build')
    b.add_argument('--val', action='append')
    b.add_argument('--test', action='append')
    b.add_argument('--output', default=None)
    b.add_argument('--config', default=str(VISION/'configs/dataset_real.yaml'))
    a = p.parse_args(argv)
    return {'capture': capture, 'import': import_labels, 'build': build}[a.cmd](a)


if __name__ == '__main__':
    sys.exit(main())
