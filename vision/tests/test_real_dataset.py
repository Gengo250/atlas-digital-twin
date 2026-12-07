"""Real-data tooling for Experiment C (scripts/real_dataset.py): capture from a video source, import of an external
YOLO 1.1 export with class mapping and validation, session-split dataset build without leakage."""
import json
import sys
from pathlib import Path
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
import real_dataset  # noqa: E402


def make_session(root, session, n, seed):
    import cv2
    d = root/'sessions'/session/'images'
    d.mkdir(parents=True)
    rng = np.random.default_rng(seed)
    for k in range(n):
        cv2.imwrite(str(d/f'cam_a_{k:06d}.jpg'), rng.integers(0, 255, (48, 64, 3), dtype=np.uint8))


def export(tmp, names, labels):
    e = tmp/'export'
    e.mkdir(parents=True, exist_ok=True)
    (e/'obj.names').write_text('\n'.join(names)+'\n')
    for stem, rows in labels.items():
        (e/f'{stem}.txt').write_text('\n'.join(rows))
    return e


def test_capture_from_a_video_file_writes_manifest_without_credentials(tmp_path):
    import cv2
    video = tmp_path/'clip.avi'
    w = cv2.VideoWriter(str(video), cv2.VideoWriter_fourcc(*'MJPG'), 5, (64, 48))
    for k in range(6):
        w.write(np.full((48, 64, 3), k*30, np.uint8))
    w.release()
    assert real_dataset.redacted('rtsp://user:secret@10.0.0.5:554/stream') == 'rtsp://10.0.0.5:554/stream'
    code = real_dataset.main(['--root', str(tmp_path/'real'), 'capture', '--source', str(video), '--source-id', 'cam_a',
                              '--session', 's1', '--every', '0', '--count', '4', '--calibrations', str(tmp_path/'none')])
    rows = [json.loads(ln) for ln in (tmp_path/'real/sessions/s1/manifest.jsonl').read_text().splitlines()]
    assert code == 0 and len(rows) == 4 and rows[0]['width'] == 64 and rows[0]['calibration_version'] is None
    assert all(len(r['sha256']) == 64 for r in rows)


def test_import_maps_classes_and_refuses_bad_annotations(tmp_path):
    root = tmp_path/'real'
    make_session(root, 's1', 3, 1)
    ex = export(tmp_path, ['pessoa', 'palete', 'carrinho'],
                {'cam_a_000000': ['0 0.5 0.5 0.2 0.4', '1 0.3 0.7 0.2 0.2', '2 0.5 0.5 0.1 0.1'], 'cam_a_000001': []})
    real_dataset.main(['--root', str(root), 'import', '--session', 's1', '--labels', str(ex),
                       '--map', 'pessoa=person,palete=pallet', '--ignore', 'carrinho'])
    out = root/'sessions/s1'
    assert (out/'labels/cam_a_000000.txt').read_text().split('\n')[:2] == ['0 0.500000 0.500000 0.200000 0.400000',
                                                                            '3 0.300000 0.700000 0.200000 0.200000']
    assert (out/'labels/cam_a_000001.txt').read_text() == ''            # annotated, empty
    assert not (out/'labels/cam_a_000002.txt').exists()                 # not annotated: excluded
    rec = json.loads((out/'annotations.json').read_text())
    assert rec['annotated'] == 2 and rec['instances']['person'] == 1 and rec['mapping']['carrinho'] is None
    bad = export(tmp_path/'b', ['pessoa'], {'cam_a_000000': ['0 0.95 0.5 0.2 0.2']})
    with pytest.raises(SystemExit, match='import refused'):
        real_dataset.main(['--root', str(root), 'import', '--session', 's1', '--labels', str(bad), '--map', 'pessoa=person'])
    unknown = export(tmp_path/'c', ['carrinho'], {'cam_a_000000': ['0 0.5 0.5 0.1 0.1']})
    with pytest.raises(SystemExit, match='import refused'):
        real_dataset.main(['--root', str(root), 'import', '--session', 's1', '--labels', str(unknown)])


def test_build_splits_by_session_and_refuses_leakage(tmp_path):
    root = tmp_path/'real'
    for k, s in enumerate(('s_train', 's_val', 's_test')):
        make_session(root, s, 2, k)
        ex = export(tmp_path/s, ['person'], {f'cam_a_{i:06d}': ['0 0.5 0.5 0.2 0.2'] for i in range(2)})
        real_dataset.main(['--root', str(root), 'import', '--session', s, '--labels', str(ex)])
    cfg = tmp_path/'dataset_real.yaml'
    assert real_dataset.main(['--root', str(root), 'build', '--val', 's_val', '--test', 's_test', '--config', str(cfg)]) == 0
    report = json.loads((root/'dataset/report.json').read_text())
    assert {k: v['sessions'] for k, v in report['splits'].items()} == {'train': ['s_train'], 'val': ['s_val'], 'test': ['s_test']}
    assert len(list((root/'dataset/images/test').iterdir())) == 2
    text = cfg.read_text()
    assert 'images/train]' in text and 'test: images/test' in text and '0: person' in text
    with pytest.raises(SystemExit, match='both val and test'):
        real_dataset.main(['--root', str(root), 'build', '--val', 's_val', '--test', 's_val', '--config', str(cfg)])
    # the same frame in two sessions that land in different splits is leakage
    import shutil
    shutil.copy(root/'sessions/s_train/images/cam_a_000000.jpg', root/'sessions/s_test/images/cam_a_000000.jpg')
    with pytest.raises(SystemExit, match='duplicate image across splits'):
        real_dataset.main(['--root', str(root), 'build', '--val', 's_val', '--test', 's_test', '--config', str(cfg)])
