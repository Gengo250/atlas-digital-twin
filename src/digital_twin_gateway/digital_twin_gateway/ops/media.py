"""Media and model artifacts in S3-compatible object storage (Phase 10), independent of Mosaico.

Objects are written under ``<kind>/<yyyy>/<mm>/<dd>/<uuid>.<ext>`` with their SHA-256, MIME type and size
recorded in ``media_assets`` (with the related event, alert or model, and the minimum role allowed to read
it). Uploads are validated (declared type must match the content's magic bytes; size limit) and the total
stored size is bounded by a quota. Expired objects are deleted by ``cleanup`` (retention). Raw video streams
are never stored continuously: only selected evidence frames and explicitly uploaded files.
"""
from datetime import datetime, timedelta, timezone
import hashlib
import io
import logging
from uuid import uuid4
from sqlalchemy import func, select
from . import schema

log = logging.getLogger('atlas.media')
MAGIC = {'image/jpeg': (b'\xff\xd8\xff',), 'image/png': (b'\x89PNG\r\n\x1a\n',), 'video/mp4': (b'ftyp',),
         'application/json': (b'{', b'['), 'text/csv': None, 'application/octet-stream': None}
EXT = {'image/jpeg': 'jpg', 'image/png': 'png', 'video/mp4': 'mp4', 'application/json': 'json', 'text/csv': 'csv',
       'application/octet-stream': 'bin'}


class MediaError(RuntimeError):
    pass


def sniff_ok(mime, data):
    if mime not in MAGIC:
        return False
    signatures = MAGIC[mime]
    if signatures is None:
        return True
    if mime == 'video/mp4':
        return data[4:8] == b'ftyp'
    head = data[:16].lstrip()
    return any(head.startswith(s) for s in signatures)


class MediaStore:
    def __init__(self, settings, db=None, metrics=None):
        self.settings, self.db, self.metrics = settings, db, metrics
        self.client = None
        self.available = False
        self.last_error = None
        if settings.object_store_endpoint:
            try:
                from minio import Minio
                self.client = Minio(settings.object_store_endpoint, access_key=settings.object_store_access_key.get_secret_value(),
                                    secret_key=settings.object_store_secret_key.get_secret_value(), secure=settings.object_store_secure)
                self.check()
            except Exception as error:
                self.last_error = str(error)[:200]
        else:
            self.last_error = 'object storage not configured'

    def check(self):
        if self.client is None:
            return False
        try:
            if not self.client.bucket_exists(self.settings.object_store_bucket):
                self.client.make_bucket(self.settings.object_store_bucket)
            self.available, self.last_error = True, None
        except Exception as error:
            self.available, self.last_error = False, str(error)[:200]
            if self.metrics:
                self.metrics.object_store_failures.labels('check').inc()
        return self.available

    def used_bytes(self):
        if self.db is None:
            return 0
        with self.db.read() as session:
            return int(session.scalar(select(func.coalesce(func.sum(schema.MediaAsset.size), 0)).where(schema.MediaAsset.deleted_at.is_(None))) or 0)

    def put(self, data, mime, kind, source, access='VIEWER', related_event=None, related_alert=None, related_model=None,
            retention_days=None, sync_record=True):
        """Store ``data``; returns the media asset dict. Raises MediaError (invalid, quota, unavailable)."""
        if self.client is None:
            raise MediaError(self.last_error or 'object storage not configured')
        if len(data) > self.settings.media_max_upload_bytes:
            raise MediaError(f'file larger than {self.settings.media_max_upload_bytes} bytes')
        if not sniff_ok(mime, data):
            raise MediaError(f'content does not match declared type {mime}')
        if access not in ('VIEWER', 'OPERATOR', 'ADMIN'):
            raise MediaError('invalid access policy')
        if self.used_bytes()+len(data) > self.settings.media_quota_bytes:
            raise MediaError('media storage quota exceeded')
        now = datetime.now(timezone.utc)
        asset_id = str(uuid4())
        key = f'{kind}/{now:%Y/%m/%d}/{asset_id}.{EXT.get(mime, "bin")}'
        digest = hashlib.sha256(data).hexdigest()
        try:
            self.client.put_object(self.settings.object_store_bucket, key, io.BytesIO(data), len(data), content_type=mime,
                                   metadata={'sha256': digest, 'source': source[:64]})
            self.available = True
        except Exception as error:
            self.available, self.last_error = False, str(error)[:200]
            if self.metrics:
                self.metrics.object_store_failures.labels('put').inc()
            raise MediaError(f'object storage unavailable: {self.last_error}') from error
        days = retention_days if retention_days is not None else self.settings.media_retention_days
        asset = dict(id=asset_id, bucket=self.settings.object_store_bucket, object_key=key, sha256=digest, mime=mime, size=len(data),
                     kind=kind, source=source[:64], related_event=related_event, related_alert=related_alert, related_model=related_model,
                     access=access, created_at=now, expires_at=now+timedelta(days=days) if days else None)
        if self.db is not None:
            if sync_record and self.db.available:
                with self.db.transaction() as session:
                    session.add(schema.MediaAsset(**asset))
            else:
                self.db.submit(lambda s: s.add(schema.MediaAsset(**asset)), 'media')
        return asset

    def get(self, asset):
        if self.client is None:
            raise MediaError('object storage not configured')
        try:
            response = self.client.get_object(asset.bucket, asset.object_key)
            try:
                data = response.read()
            finally:
                response.close()
                response.release_conn()
        except Exception as error:
            if self.metrics:
                self.metrics.object_store_failures.labels('get').inc()
            raise MediaError(f'object storage unavailable: {str(error)[:200]}') from error
        if hashlib.sha256(data).hexdigest() != asset.sha256:
            raise MediaError('stored object checksum mismatch')
        return data

    def cleanup(self):
        """Delete expired objects (retention); returns the number removed."""
        if self.db is None or self.client is None:
            return 0
        now = datetime.now(timezone.utc)
        removed = 0
        with self.db.transaction() as session:
            rows = session.scalars(select(schema.MediaAsset).where(schema.MediaAsset.expires_at < now, schema.MediaAsset.deleted_at.is_(None)).limit(500)).all()
            for row in rows:
                try:
                    self.client.remove_object(row.bucket, row.object_key)
                    row.deleted_at = now
                    removed += 1
                except Exception:
                    if self.metrics:
                        self.metrics.object_store_failures.labels('delete').inc()
        return removed
