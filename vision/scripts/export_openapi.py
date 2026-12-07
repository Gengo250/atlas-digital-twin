#!/usr/bin/env python3
"""Write the perception service's OpenAPI contract to shared/schemas/perception.openapi.json (--check: drift).

The app is built without a model or cameras (the routes and their schemas do not depend on them)."""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT/'scripts'))
OUT = ROOT.parent/'shared/schemas/perception.openapi.json'


class _NoModel:
    names = []

    def __init__(self, *a, **k):
        pass


def build():
    import yaml
    from atlas_vision import perception
    import serve_perception
    perception.Detector = _NoModel
    config = yaml.safe_load((ROOT/'configs/inference.yaml').read_text())
    config.update(report_to_gateway=False, ros={'enabled': False}, sources_file=str(ROOT/'configs/sources.yaml'))
    app = serve_perception.create_app(config, [], None)
    return json.dumps(app.openapi(), indent=2, ensure_ascii=False, sort_keys=True)+'\n'


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--check', action='store_true')
    text = build()
    if p.parse_args().check:
        if not OUT.exists() or OUT.read_text() != text:
            raise SystemExit(f'OpenAPI drift: run vision/scripts/export_openapi.py ({OUT})')
        return
    OUT.write_text(text)
    print(OUT)


if __name__ == '__main__':
    main()
