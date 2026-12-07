"""Versioned configuration of twin entities and video sources (Phase 11).

Seeded from the compiled scene (AMRs, forklifts, workers, stations, zones, fixed cameras). Operators may edit
labels, descriptive attributes, source associations and activation; every change bumps ``version`` and is
recorded in ``config_changes`` (optimistic concurrency: the caller states the version it edited).
Geometry (poses, polygons, camera placement) is refused here: the compiled scene and the campus graph stay
authoritative and change only through the scene compiler and the graph builder.
"""
from datetime import datetime, timezone
import json
import re
from sqlalchemy import select
from . import schema

GEOMETRY_KEYS = {'x', 'y', 'z', 'yaw', 'pitch', 'pose', 'position', 'polygon', 'path', 'width', 'length', 'geometry',
                 'footprint', 'points', 'radius', 'centre_offset', 'level_z'}
SOURCE_KINDS = ('sim_fixed', 'sim_onboard', 'file', 'usb', 'rtsp', 'http')
ID = re.compile(r'^[A-Za-z0-9_.:\-]{1,64}$')


class ConfigError(ValueError):
    def __init__(self, message, status=422):
        super().__init__(message)
        self.status = status


def utcnow():
    return datetime.now(timezone.utc)


def insert_ignore(session, model, data, key):
    """INSERT ... ON CONFLICT DO NOTHING (idempotent writes: event ids are stable)."""
    dialect = session.bind.dialect.name if session.bind is not None else ''
    if dialect == 'postgresql':
        from sqlalchemy.dialects.postgresql import insert
    elif dialect == 'sqlite':
        from sqlalchemy.dialects.sqlite import insert
    else:
        if session.get(model, data[key]) is None:
            session.add(model(**data))
        return
    session.execute(insert(model).values(**data).on_conflict_do_nothing(index_elements=[key]))


def scene_entities(scene, zones, fleet):
    now = utcnow()
    out = []
    for r in fleet:
        out.append(dict(id=r.id, kind='amr', label=r.id.upper().replace('_', '-'), attributes={'namespace': r.namespace or '/'},
                        source_ids=[f'onboard:{r.id}'], updated_at=now))
    agents = scene.get('agents', {})
    for f in agents.get('forklifts', ()):
        out.append(dict(id=f['id'], kind='forklift', label=f['id'], attributes={'loop': f.get('loop')}, source_ids=[], updated_at=now))
    roles = agents.get('roles', {})
    for w in agents.get('workers', ()):
        out.append(dict(id=w['id'], kind='human', label=w['id'], attributes={'role': roles.get(w.get('role'), {}).get('name', w.get('role'))},
                        source_ids=[], updated_at=now))
    for s in scene.get('stations', ()):
        out.append(dict(id=s['id'], kind='station', label=s.get('label', s['id']), attributes={'station_kind': s.get('kind'), 'area': s.get('zone')},
                        source_ids=[], updated_at=now))
    for z in zones:
        if z.parent is None and z.kind != 'station':             # station discs share the station's id
            out.append(dict(id=z.id, kind='zone', label=z.id, attributes={'zone_kind': z.kind, 'capacity': z.capacity}, source_ids=[], updated_at=now))
    for c in scene.get('cameras', ()):
        out.append(dict(id=c['id'], kind='camera', label=c.get('label', c['id']), attributes={'resolution': c.get('resolution')},
                        source_ids=[f'fixed:{c["id"]}'], updated_at=now))
    return out


def scene_sources(scene, fleet):
    now = utcnow()
    out = [dict(id=f'fixed:{c["id"]}', kind='sim_fixed', label=c.get('label', c['id']), entity_id=c['id'], zone_ids=[],
                config={'camera_id': c['id'], 'resolution': c.get('resolution')}, created_at=now, updated_at=now)
           for c in scene.get('cameras', ())]
    out += [dict(id=f'onboard:{r.id}', kind='sim_onboard', label=f'{r.id.upper().replace("_", "-")} · Câmera embarcada', entity_id=r.id, zone_ids=[],
                 config={'robot_id': r.id}, created_at=now, updated_at=now) for r in fleet]
    return out


def seed_from_scene(db, scene_path, zones, settings):
    """Insert configuration records for scene entities and simulated sources that have none yet."""
    if scene_path is None:
        return 0
    scene = json.loads(open(scene_path).read())
    entities, sources = scene_entities(scene, zones, settings.fleet), scene_sources(scene, settings.fleet)
    with db.transaction() as session:
        have = set(session.scalars(select(schema.EntityConfig.id)))
        have_src = set(session.scalars(select(schema.CameraSource.id)))
        for e in entities:
            if e['id'] not in have:
                have.add(e['id'])
                session.add(schema.EntityConfig(**e, origin='scene', version=1))
        for s in sources:
            if s['id'] not in have_src:
                session.add(schema.CameraSource(**s, active=True, version=1))
    return len(entities)+len(sources)


def _entity(row):
    return {'id': row.id, 'kind': row.kind, 'label': row.label, 'attributes': row.attributes, 'source_ids': row.source_ids,
            'active': row.active, 'version': row.version, 'origin': row.origin, 'updated_at': row.updated_at, 'updated_by': row.updated_by}


def _source(row):
    cfg = dict(row.config or {})
    if 'url' in cfg:
        cfg['url'] = redact_url(cfg['url'])
    return {'id': row.id, 'kind': row.kind, 'label': row.label, 'entity_id': row.entity_id, 'zone_ids': row.zone_ids, 'config': cfg,
            'settings': dict(row.settings or {}), 'active': row.active, 'version': row.version, 'created_at': row.created_at,
            'updated_at': row.updated_at}


def redact_url(url):
    """rtsp://user:pass@host → rtsp://user:***@host (credentials never leave the server)."""
    return re.sub(r'(://[^:/@]+):[^@]*@', r'\1:***@', str(url))


def _check_attributes(attributes):
    if not isinstance(attributes, dict):
        raise ConfigError('attributes must be an object')
    bad = sorted(GEOMETRY_KEYS & {k.lower() for k in attributes})
    if bad:
        raise ConfigError(f'geometry is authoritative in the compiled scene/graph; not editable here: {", ".join(bad)}')
    if len(json.dumps(attributes, default=str)) > 4096:
        raise ConfigError('attributes too large')


class ConfigStore:
    def __init__(self, db):
        self.db = db

    def entities(self, kind=None):
        with self.db.read() as session:
            q = select(schema.EntityConfig).order_by(schema.EntityConfig.kind, schema.EntityConfig.id)
            if kind:
                q = q.where(schema.EntityConfig.kind == kind)
            return [_entity(r) for r in session.scalars(q)]

    def update_entity(self, entity_id, changes, version, actor):
        allowed = {'label', 'attributes', 'source_ids', 'active'}
        unknown = set(changes)-allowed
        if unknown:
            raise ConfigError(f'fields not editable: {", ".join(sorted(unknown))} (geometry belongs to the compiled scene)')
        if 'attributes' in changes:
            _check_attributes(changes['attributes'])
        if 'label' in changes and not (1 <= len(str(changes['label'])) <= 128):
            raise ConfigError('label must have 1–128 characters')
        if 'source_ids' in changes and (not isinstance(changes['source_ids'], list) or len(changes['source_ids']) > 16
                                        or not all(isinstance(s, str) and ID.match(s) for s in changes['source_ids'])):
            raise ConfigError('source_ids must be a list of up to 16 ids')
        with self.db.transaction() as session:
            row = session.get(schema.EntityConfig, entity_id, with_for_update=True)
            if row is None:
                raise ConfigError('entity not found', 404)
            if row.version != version:
                raise ConfigError(f'version conflict: current version is {row.version}', 409)
            before = _entity(row)
            for k, v in changes.items():
                setattr(row, k, v)
            row.version += 1
            row.updated_at, row.updated_by = utcnow(), actor
            if row.origin == 'scene':
                row.origin = 'operator'
            session.add(schema.ConfigChange(target_type='entity', target_id=entity_id, version=row.version, actor=actor, at=row.updated_at,
                                            change={k: {'from': before[k], 'to': v} for k, v in changes.items()}))
            return _entity(row)

    def sources(self):
        with self.db.read() as session:
            return [_source(r) for r in session.scalars(select(schema.CameraSource).order_by(schema.CameraSource.id))]

    def source_secret_config(self, source_id):
        """Full configuration (credentials included) for the perception service only."""
        with self.db.read() as session:
            row = session.get(schema.CameraSource, source_id)
            return None if row is None else {'id': row.id, 'kind': row.kind, 'config': dict(row.config or {}), 'active': row.active,
                                             'entity_id': row.entity_id}

    def create_source(self, data, actor):
        sid, kind = data.get('id', ''), data.get('kind')
        if not ID.match(sid):
            raise ConfigError('invalid source id')
        if kind not in ('file', 'usb', 'rtsp', 'http'):
            raise ConfigError('only file, usb, rtsp and http sources are created here (simulated sources come from the scene)')
        cfg = data.get('config') or {}
        validate_source_config(kind, cfg)
        now = utcnow()
        with self.db.transaction() as session:
            if session.get(schema.CameraSource, sid) is not None:
                raise ConfigError('source already exists', 409)
            row = schema.CameraSource(id=sid, kind=kind, label=str(data.get('label') or sid)[:128], entity_id=data.get('entity_id'),
                                      zone_ids=list(data.get('zone_ids') or [])[:64], config=cfg, active=bool(data.get('active', True)),
                                      version=1, created_at=now, updated_at=now)
            session.add(row)
            session.add(schema.ConfigChange(target_type='source', target_id=sid, version=1, actor=actor, at=now,
                                            change={'created': {**_source(row), 'created_at': None, 'updated_at': None}}))
            return _source(row)

    def update_source(self, source_id, changes, version, actor):
        allowed = {'label', 'entity_id', 'zone_ids', 'config', 'active'}
        unknown = set(changes)-allowed
        if unknown:
            raise ConfigError(f'fields not editable: {", ".join(sorted(unknown))}')
        with self.db.transaction() as session:
            row = session.get(schema.CameraSource, source_id, with_for_update=True)
            if row is None:
                raise ConfigError('source not found', 404)
            if row.version != version:
                raise ConfigError(f'version conflict: current version is {row.version}', 409)
            if 'config' in changes:
                if row.kind.startswith('sim_'):
                    raise ConfigError('simulated source placement comes from the compiled scene')
                validate_source_config(row.kind, changes['config'])
            before = _source(row)
            for k, v in changes.items():
                setattr(row, k, v)
            row.version += 1
            row.updated_at = utcnow()
            redacted = {k: ({'from': before[k], 'to': _source(row)[k]}) for k in changes}
            session.add(schema.ConfigChange(target_type='source', target_id=source_id, version=row.version, actor=actor, at=row.updated_at,
                                            change=json.loads(json.dumps(redacted, default=str))))
            return _source(row)

    def update_source_settings(self, source_id, settings, version, actor):
        """Perception settings of a source (Phase 15): validated, versioned, recorded in config_changes. ``settings``
        is a patch: keys set to null go back to the profile default. Geometry is refused like everywhere here."""
        patch = validate_source_settings(settings)
        with self.db.transaction() as session:
            row = session.get(schema.CameraSource, source_id, with_for_update=True)
            if row is None:
                raise ConfigError('source not found', 404)
            if row.version != version:
                raise ConfigError(f'version conflict: current version is {row.version}', 409)
            before = dict(row.settings or {})
            after = dict(before)
            for k, v in patch.items():
                if v is None and k not in NULLABLE_SETTINGS:
                    after.pop(k, None)
                else:
                    after[k] = v
            if after == before:
                return _source(row)
            row.settings = after
            row.version += 1
            row.updated_at = utcnow()
            session.add(schema.ConfigChange(target_type='source_settings', target_id=source_id, version=row.version, actor=actor, at=row.updated_at,
                                            change={k: {'from': before.get(k), 'to': after.get(k)} for k in sorted(set(before) | set(after))
                                                    if before.get(k) != after.get(k)}))
            return _source(row)

    def history(self, target_id, limit=50):
        with self.db.read() as session:
            rows = session.scalars(select(schema.ConfigChange).where(schema.ConfigChange.target_id == target_id)
                                   .order_by(schema.ConfigChange.id.desc()).limit(limit))
            return [{'version': r.version, 'actor': r.actor, 'at': r.at, 'target_type': r.target_type, 'change': r.change} for r in rows]

    # ------------------------------------------------------------ calibrations
    def calibrations(self, source_id):
        with self.db.read() as session:
            rows = session.scalars(select(schema.CameraCalibration).where(schema.CameraCalibration.source_id == source_id)
                                   .order_by(schema.CameraCalibration.id.desc()))
            return [{'version': r.version, 'method': r.method, 'valid': r.valid, 'active': r.active, 'reprojection_error_px': r.reprojection_error_px,
                     'created_at': r.created_at, 'data': r.data} for r in rows]

    def add_calibration(self, source_id, calibration, actor, activate=False):
        version, method = str(calibration.get('version', ''))[:32], str(calibration.get('method', ''))[:32]
        if not version or not method:
            raise ConfigError('calibration needs version and method')
        valid = bool(calibration.get('valid'))
        now = utcnow()
        with self.db.transaction() as session:
            if session.get(schema.CameraSource, source_id) is None:
                raise ConfigError('source not found', 404)
            existing = session.scalar(select(schema.CameraCalibration).where(schema.CameraCalibration.source_id == source_id,
                                                                             schema.CameraCalibration.version == version))
            if existing is None:
                existing = schema.CameraCalibration(source_id=source_id, version=version, method=method, valid=valid, active=False,
                                                    reprojection_error_px=calibration.get('reprojection_error_px'), data=calibration,
                                                    created_at=now)
                session.add(existing)
                session.flush()
            if activate:
                if not valid:
                    raise ConfigError('an invalid calibration cannot be activated')
                for r in session.scalars(select(schema.CameraCalibration).where(schema.CameraCalibration.source_id == source_id)):
                    r.active = r.version == version
            session.add(schema.ConfigChange(target_type='calibration', target_id=source_id, version=0, actor=actor, at=now,
                                            change={'calibration': version, 'method': method, 'valid': valid, 'activated': activate}))
        return {'source_id': source_id, 'version': version, 'valid': valid, 'active': activate}


def validate_source_config(kind, cfg):
    if not isinstance(cfg, dict):
        raise ConfigError('config must be an object')
    if kind == 'file':
        path = str(cfg.get('path', ''))
        if not path.lower().endswith(('.mp4', '.avi', '.mkv', '.mov')):
            raise ConfigError('file source needs a video path (.mp4, .avi, .mkv, .mov)')
        if '..' in path.split('/'):
            raise ConfigError('relative parent paths are not allowed')
    elif kind == 'usb':
        if not isinstance(cfg.get('device'), (int, str)):
            raise ConfigError('usb source needs a device index or /dev/video path')
    elif kind in ('rtsp', 'http'):
        url = str(cfg.get('url', ''))
        if not url.startswith(('rtsp://', 'rtsps://') if kind == 'rtsp' else ('http://', 'https://')):
            raise ConfigError(f'{kind} source needs a {kind} URL')
    for k in ('fps', 'width', 'height'):
        if k in cfg and not (isinstance(cfg[k], (int, float)) and 0 < cfg[k] <= 8192):
            raise ConfigError(f'invalid {k}')


# Perception settings of a source (same rules as vision/atlas_vision/camera_control.py: the perception service
# validates again before applying them).
SETTINGS_BOOL = ('inference_enabled', 'occupancy')
SETTINGS_RATE = ('inference_fps', 'preview_fps')
QUALITIES = ('auto', 'low', 'medium', 'high')
IMAGE_SIZES = (480, 640, 800, 960, 1280)
NULLABLE_SETTINGS = ('image_size', 'confidence_threshold')
SETTINGS_KEYS = SETTINGS_BOOL+SETTINGS_RATE+('preview_quality',)+NULLABLE_SETTINGS


def validate_source_settings(settings):
    if not isinstance(settings, dict) or not settings:
        raise ConfigError('settings must be a non-empty object')
    unknown = set(settings)-set(SETTINGS_KEYS)
    if unknown:
        raise ConfigError(f'unknown settings: {", ".join(sorted(unknown))}')
    out = {}
    for k, v in settings.items():
        if v is None:
            out[k] = None
        elif k in SETTINGS_BOOL:
            if not isinstance(v, bool):
                raise ConfigError(f'{k} must be true or false')
            out[k] = v
        elif k in SETTINGS_RATE:
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not (.2 <= v <= 15):
                raise ConfigError(f'{k} must be between 0.2 and 15')
            out[k] = float(v)
        elif k == 'preview_quality':
            if v not in QUALITIES:
                raise ConfigError(f'preview_quality must be one of {", ".join(QUALITIES)}')
            out[k] = v
        elif k == 'image_size':
            if v not in IMAGE_SIZES:
                raise ConfigError(f'image_size must be one of {", ".join(map(str, IMAGE_SIZES))}')
            out[k] = v
        elif k == 'confidence_threshold':
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not (.05 <= v <= .95):
                raise ConfigError('confidence_threshold must be between 0.05 and 0.95')
            out[k] = float(v)
    return out
