"""Operational database administration (run by the operator; never by the Gateway at start-up).

    python -m digital_twin_gateway.ops.cli migrate [--revision head]       apply Alembic migrations
    python -m digital_twin_gateway.ops.cli revision -m "message"          autogenerate a migration (development)
    python -m digital_twin_gateway.ops.cli current                         show the applied revision
    python -m digital_twin_gateway.ops.cli create-user USER --role ADMIN [--display-name N]   password from a prompt
                                                                           or ATLAS_NEW_USER_PASSWORD
    python -m digital_twin_gateway.ops.cli seed-dev                        development users (passwords printed once)
    python -m digital_twin_gateway.ops.cli register-model --checkpoint P --version V [--metrics M.json] [--status validated]
    python -m digital_twin_gateway.ops.cli check                           connectivity + revision

The database URL comes from TWIN_DATABASE_URL (infrastructure/atlas.sh exports it from .env). Credentials
are never printed. ``seed-dev`` refuses to run unless ATLAS_ENVIRONMENT=development.
"""
import argparse
from datetime import datetime, timezone
import getpass
import hashlib
import json
import os
from pathlib import Path
import secrets
import sys

HERE = Path(__file__).resolve().parent


def alembic_config(url):
    from alembic.config import Config
    cfg = Config()
    cfg.set_main_option('script_location', str(HERE/'migrations'))
    cfg.set_main_option('sqlalchemy.url', url.replace('%', '%%'))
    return cfg


def database_url():
    url = os.environ.get('TWIN_DATABASE_URL')
    if not url:
        sys.exit('TWIN_DATABASE_URL is not set (source .env via infrastructure/atlas.sh)')
    return url


def open_db(url):
    from .db import Database
    db = Database(url, pool_size=1)
    if not db.available:
        sys.exit(f'database unavailable: {db.last_error}')
    return db


def create_user(db, username, password, roles, display_name=None, must_change=False):
    from .auth import Audit, AuthService
    from .settings import OpsSettings
    auth = AuthService(OpsSettings(), db, Audit(None))
    with db.transaction() as session:
        auth.create_user(session, username, password, roles, display_name, must_change)
    print(f'user {username} created with roles {",".join(roles)}')


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='command', required=True)
    m = sub.add_parser('migrate')
    m.add_argument('--revision', default='head')
    r = sub.add_parser('revision')
    r.add_argument('-m', '--message', required=True)
    sub.add_parser('current')
    sub.add_parser('check')
    u = sub.add_parser('create-user')
    u.add_argument('username')
    u.add_argument('--role', action='append', choices=['ADMIN', 'OPERATOR', 'VIEWER'], required=True)
    u.add_argument('--display-name')
    u.add_argument('--must-change-password', action='store_true')
    sub.add_parser('seed-dev')
    g = sub.add_parser('register-model')
    g.add_argument('--checkpoint', required=True)
    g.add_argument('--version', required=True)
    g.add_argument('--id')
    g.add_argument('--architecture', default='yolo26n')
    g.add_argument('--dataset-version')
    g.add_argument('--metrics', help='JSON file with evaluation metrics (validation/test, by split)')
    g.add_argument('--run-json', help='training run.json (config, dataset, commit)')
    g.add_argument('--status', default='registered', choices=['registered', 'validated', 'active', 'retired'])
    g.add_argument('--input-size', type=int, default=640)
    g.add_argument('--confidence', type=float, default=.35)
    a = p.parse_args(argv)
    url = database_url()
    if a.command == 'migrate':
        from alembic import command
        command.upgrade(alembic_config(url), a.revision)
        print(f'migrated to {a.revision}')
    elif a.command == 'revision':
        from alembic import command
        command.revision(alembic_config(url), message=a.message, autogenerate=True)
    elif a.command == 'current':
        from alembic import command
        command.current(alembic_config(url), verbose=False)
    elif a.command == 'check':
        db = open_db(url)
        from sqlalchemy import text
        with db.read() as session:
            try:
                version = session.execute(text('select version_num from alembic_version')).scalar()
            except Exception:
                version = None
        print(json.dumps({'database': 'online', 'revision': version}))
    elif a.command == 'create-user':
        password = os.environ.get('ATLAS_NEW_USER_PASSWORD') or getpass.getpass('password: ')
        if not os.environ.get('ATLAS_NEW_USER_PASSWORD') and getpass.getpass('repeat: ') != password:
            sys.exit('passwords differ')
        db = open_db(url)
        try:
            create_user(db, a.username, password, a.role, a.display_name, a.must_change_password)
        except ValueError as error:
            sys.exit(str(error))
    elif a.command == 'seed-dev':
        if os.environ.get('ATLAS_ENVIRONMENT') != 'development':
            sys.exit('seed-dev only runs with ATLAS_ENVIRONMENT=development')
        db = open_db(url)
        out = {}
        for username, roles in (('admin', ['ADMIN']), ('operador', ['OPERATOR']), ('visualizador', ['VIEWER'])):
            password = secrets.token_urlsafe(12)
            try:
                create_user(db, username, password, roles, must_change=False)
                out[username] = password
            except ValueError as error:
                print(f'{username}: {error}')
        if out:
            target = Path(os.environ.get('ATLAS_DEV_CREDENTIALS', Path.cwd()/'.dev-credentials.json'))
            target.write_text(json.dumps(out, indent=1))
            os.chmod(target, 0o600)
            print(f'development credentials written to {target} (mode 600, git-ignored); not printed')
    elif a.command == 'register-model':
        from . import schema
        ckpt = Path(a.checkpoint).resolve()
        if not ckpt.is_file():
            sys.exit(f'checkpoint not found: {ckpt}')
        sha = hashlib.sha256(ckpt.read_bytes()).hexdigest()
        run = json.loads(Path(a.run_json).read_text()) if a.run_json else {}
        metrics = json.loads(Path(a.metrics).read_text()) if a.metrics else {}
        too_long = [s for s in (metrics.get('splits') or {}) if len(s) > 16]
        if too_long:
            sys.exit(f'split names longer than 16 characters (evaluation_results.split): {too_long}')
        db = open_db(url)
        now = datetime.now(timezone.utc)
        model_id = a.id or f'{a.architecture}:{a.version}:{sha[:12]}'
        with db.transaction() as session:
            row = session.get(schema.ModelVersion, model_id)
            if row is None:
                row = schema.ModelVersion(id=model_id, registered_at=now)
                session.add(row)
            row.version, row.architecture, row.checkpoint_sha256, row.checkpoint_path = a.version, a.architecture, sha, str(ckpt)
            row.dataset_version = a.dataset_version or (run.get('dataset') or {}).get('config_sha256_16')
            row.training_config = run.get('config') or run.get('arguments') or {}
            row.code_commit = (run.get('dataset') or {}).get('git_commit') or run.get('git_commit')
            row.metrics, row.classes = metrics, ['person', 'forklift', 'amr', 'pallet', 'box', 'cone']
            row.input_size, row.confidence, row.status = a.input_size, a.confidence, a.status
            trained = run.get('finished_at') or run.get('started_at')
            row.trained_at = datetime.fromisoformat(trained) if isinstance(trained, str) else None
            if a.status == 'active':
                row.activated_at = now
            session.flush()             # the model row first: evaluation_results references it (no ORM relationship orders them)
            for split, values in (metrics.get('splits') or {}).items():
                session.add(schema.EvaluationResult(model_id=model_id, dataset_id=row.dataset_version, split=split, kind=metrics.get('kind', 'detection'),
                                                    metrics=values, created_at=now))
        print(f'model {model_id} registered ({a.status})')


if __name__ == '__main__':
    main()
