"""Operational database schema (SQLAlchemy 2.0). Application-owned PostgreSQL database, independent of
Mosaico's catalog. Migrations: ``digital_twin_gateway/ops/migrations`` (Alembic).

Timestamps are timezone-aware UTC (wall clock); ``sim_time`` columns hold simulation seconds where the
record came from the simulated runtime (the clock domain is explicit in every event).
"""
from datetime import datetime
from sqlalchemy import (BigInteger, Boolean, DateTime, Float, ForeignKey, Index, Integer, String, Text, UniqueConstraint,
                        text)
from sqlalchemy.dialects.postgresql import JSONB
from sqlalchemy.orm import DeclarativeBase, Mapped, mapped_column
from sqlalchemy.types import JSON

JSONType = JSON().with_variant(JSONB(), 'postgresql')
# 64-bit surrogate keys; SQLite (tests) autoincrements only INTEGER PRIMARY KEY.
BigId = BigInteger().with_variant(Integer(), 'sqlite')


class Base(DeclarativeBase):
    pass


def ts(nullable=False, index=False):
    return mapped_column(DateTime(timezone=True), nullable=nullable, index=index)


# ------------------------------------------------------------------ identity and access
class Role(Base):
    __tablename__ = 'roles'
    id: Mapped[str] = mapped_column(String(16), primary_key=True)
    description: Mapped[str] = mapped_column(String(256))


class User(Base):
    __tablename__ = 'users'
    id: Mapped[str] = mapped_column(String(36), primary_key=True)
    username: Mapped[str] = mapped_column(String(64), unique=True)
    display_name: Mapped[str] = mapped_column(String(128))
    password_hash: Mapped[str] = mapped_column(String(256))
    active: Mapped[bool] = mapped_column(Boolean, default=True)
    must_change_password: Mapped[bool] = mapped_column(Boolean, default=False)
    created_at: Mapped[datetime] = ts()
    updated_at: Mapped[datetime] = ts()
    password_changed_at: Mapped[datetime] = ts()


class UserRole(Base):
    __tablename__ = 'user_roles'
    user_id: Mapped[str] = mapped_column(ForeignKey('users.id', ondelete='CASCADE'), primary_key=True)
    role_id: Mapped[str] = mapped_column(ForeignKey('roles.id'), primary_key=True)


class AuthSession(Base):
    """Server-side login session; the browser holds only an opaque random token (HttpOnly cookie), the
    database only its SHA-256."""
    __tablename__ = 'auth_sessions'
    id: Mapped[str] = mapped_column(String(64), primary_key=True)
    user_id: Mapped[str] = mapped_column(ForeignKey('users.id', ondelete='CASCADE'), index=True)
    created_at: Mapped[datetime] = ts()
    expires_at: Mapped[datetime] = ts(index=True)
    last_seen_at: Mapped[datetime] = ts()
    revoked_at: Mapped[datetime | None] = ts(nullable=True)
    ip: Mapped[str | None] = mapped_column(String(64), nullable=True)
    user_agent: Mapped[str | None] = mapped_column(String(256), nullable=True)


class AuditLog(Base):
    __tablename__ = 'audit_logs'
    id: Mapped[int] = mapped_column(BigId, primary_key=True, autoincrement=True)
    at: Mapped[datetime] = ts(index=True)
    actor_id: Mapped[str | None] = mapped_column(String(36), nullable=True, index=True)
    actor_name: Mapped[str] = mapped_column(String(64))
    action: Mapped[str] = mapped_column(String(64), index=True)
    target_type: Mapped[str | None] = mapped_column(String(32), nullable=True)
    target_id: Mapped[str | None] = mapped_column(String(128), nullable=True)
    result: Mapped[str] = mapped_column(String(16))
    detail: Mapped[dict] = mapped_column(JSONType, default=dict)
    ip: Mapped[str | None] = mapped_column(String(64), nullable=True)
    correlation_id: Mapped[str | None] = mapped_column(String(64), nullable=True)


# ------------------------------------------------------------------ sessions, events, missions
class TwinSession(Base):
    """One Gateway run (its world-state session id): live operation or an isolated scenario run."""
    __tablename__ = 'twin_sessions'
    id: Mapped[str] = mapped_column(String(64), primary_key=True)
    kind: Mapped[str] = mapped_column(String(16))
    started_at: Mapped[datetime] = ts(index=True)
    ended_at: Mapped[datetime | None] = ts(nullable=True)
    ended_reason: Mapped[str | None] = mapped_column(String(64), nullable=True)
    engine_session_id: Mapped[str | None] = mapped_column(String(64), nullable=True)
    scenario_run_id: Mapped[str | None] = mapped_column(String(64), nullable=True, index=True)
    info: Mapped[dict] = mapped_column(JSONType, default=dict)


class OperationalEvent(Base):
    __tablename__ = 'operational_events'
    event_id: Mapped[str] = mapped_column(String(64), primary_key=True)
    session_id: Mapped[str | None] = mapped_column(String(64), nullable=True)
    entity_id: Mapped[str | None] = mapped_column(String(128), nullable=True)
    event_type: Mapped[str] = mapped_column(String(48))
    observed_at: Mapped[datetime] = ts()
    received_at: Mapped[datetime] = ts()
    sim_time: Mapped[float | None] = mapped_column(Float, nullable=True)
    clock_domain: Mapped[str] = mapped_column(String(8))
    source: Mapped[str] = mapped_column(String(32))
    source_id: Mapped[str | None] = mapped_column(String(64), nullable=True)
    source_seq: Mapped[int | None] = mapped_column(BigInteger, nullable=True)
    confidence: Mapped[float | None] = mapped_column(Float, nullable=True)
    schema_version: Mapped[str] = mapped_column(String(8))
    model_version: Mapped[str | None] = mapped_column(String(128), nullable=True)
    calibration_version: Mapped[str | None] = mapped_column(String(32), nullable=True)
    correlation_id: Mapped[str | None] = mapped_column(String(64), nullable=True, index=True)
    payload: Mapped[dict] = mapped_column(JSONType, default=dict)
    __table_args__ = (Index('ix_events_observed', 'observed_at'), Index('ix_events_type_observed', 'event_type', 'observed_at'),
                      Index('ix_events_entity_observed', 'entity_id', 'observed_at'),
                      Index('ix_events_session_observed', 'session_id', 'observed_at'))


class MissionRecord(Base):
    __tablename__ = 'missions'
    id: Mapped[str] = mapped_column(String(64), primary_key=True)
    session_id: Mapped[str | None] = mapped_column(String(64), nullable=True, index=True)
    robot_id: Mapped[str] = mapped_column(String(64))
    destination: Mapped[str] = mapped_column(String(64))
    strategy: Mapped[str] = mapped_column(String(16))
    status: Mapped[str] = mapped_column(String(16), index=True)
    detail: Mapped[str | None] = mapped_column(String(256), nullable=True)
    created_at: Mapped[datetime] = ts(index=True)
    started_at: Mapped[datetime | None] = ts(nullable=True)
    ended_at: Mapped[datetime | None] = ts(nullable=True)
    updated_at: Mapped[datetime] = ts()
    sim_created: Mapped[float | None] = mapped_column(Float, nullable=True)
    sim_ended: Mapped[float | None] = mapped_column(Float, nullable=True)
    planned_distance_m: Mapped[float | None] = mapped_column(Float, nullable=True)
    travelled_m: Mapped[float] = mapped_column(Float, default=0.)
    duration_s: Mapped[float | None] = mapped_column(Float, nullable=True)
    waiting_s: Mapped[float] = mapped_column(Float, default=0.)
    waiting_by_reason: Mapped[dict] = mapped_column(JSONType, default=dict)
    replans: Mapped[int] = mapped_column(Integer, default=0)
    recoveries: Mapped[int] = mapped_column(Integer, default=0)
    route_revisions: Mapped[int] = mapped_column(Integer, default=0)
    yields: Mapped[int] = mapped_column(Integer, default=0)
    energy_wh: Mapped[float | None] = mapped_column(Float, nullable=True)
    interrupted: Mapped[bool] = mapped_column(Boolean, default=False)
    scenario_run_id: Mapped[str | None] = mapped_column(String(64), nullable=True, index=True)
    __table_args__ = (Index('ix_missions_robot_created', 'robot_id', 'created_at'),)


class MissionStatusHistory(Base):
    __tablename__ = 'mission_status_history'
    id: Mapped[int] = mapped_column(BigId, primary_key=True, autoincrement=True)
    mission_id: Mapped[str] = mapped_column(ForeignKey('missions.id', ondelete='CASCADE'), index=True)
    status: Mapped[str] = mapped_column(String(16))
    detail: Mapped[str | None] = mapped_column(String(256), nullable=True)
    waiting_for: Mapped[str | None] = mapped_column(String(16), nullable=True)
    waiting_on: Mapped[str | None] = mapped_column(String(64), nullable=True)
    at: Mapped[datetime] = ts()
    sim_time: Mapped[float | None] = mapped_column(Float, nullable=True)


class MissionRouteRevision(Base):
    __tablename__ = 'mission_route_revisions'
    id: Mapped[int] = mapped_column(BigId, primary_key=True, autoincrement=True)
    mission_id: Mapped[str] = mapped_column(ForeignKey('missions.id', ondelete='CASCADE'), index=True)
    revision: Mapped[int] = mapped_column(Integer)
    reason: Mapped[str] = mapped_column(String(32))
    algorithm: Mapped[str] = mapped_column(String(16))
    distance_m: Mapped[float] = mapped_column(Float)
    planning_ms: Mapped[float] = mapped_column(Float)
    corridors: Mapped[list] = mapped_column(JSONType, default=list)
    closed_connections: Mapped[list] = mapped_column(JSONType, default=list)
    blocking: Mapped[list] = mapped_column(JSONType, default=list)
    restriction_sources: Mapped[list] = mapped_column(JSONType, default=list)
    path: Mapped[list] = mapped_column(JSONType, default=list)
    at: Mapped[datetime] = ts()
    sim_time: Mapped[float | None] = mapped_column(Float, nullable=True)
    __table_args__ = (UniqueConstraint('mission_id', 'revision', name='uq_route_revision'),)


class WorldSnapshot(Base):
    """Compact world snapshots for replay (entity poses, missions, obstacles, occupancy, restrictions)."""
    __tablename__ = 'world_snapshots'
    id: Mapped[int] = mapped_column(BigId, primary_key=True, autoincrement=True)
    session_id: Mapped[str] = mapped_column(String(64))
    seq: Mapped[int] = mapped_column(BigInteger)
    at: Mapped[datetime] = ts()
    sim_time: Mapped[float | None] = mapped_column(Float, nullable=True)
    payload: Mapped[dict] = mapped_column(JSONType)
    __table_args__ = (Index('ix_snapshots_session_at', 'session_id', 'at'), UniqueConstraint('session_id', 'seq', name='uq_snapshot_seq'))


# ------------------------------------------------------------------ perception and occupancy
class PerceptionObservation(Base):
    __tablename__ = 'perception_observations'
    id: Mapped[int] = mapped_column(BigId, primary_key=True, autoincrement=True)
    session_id: Mapped[str | None] = mapped_column(String(64), nullable=True)
    source_id: Mapped[str] = mapped_column(String(64))
    track_id: Mapped[str] = mapped_column(String(128))
    object_id: Mapped[str | None] = mapped_column(String(64), nullable=True)
    class_name: Mapped[str] = mapped_column(String(16))
    confidence: Mapped[float] = mapped_column(Float)
    x: Mapped[float] = mapped_column(Float)
    y: Mapped[float] = mapped_column(Float)
    sigma_m: Mapped[float] = mapped_column(Float)
    at: Mapped[datetime] = ts()
    sim_time: Mapped[float | None] = mapped_column(Float, nullable=True)
    frame_seq: Mapped[int | None] = mapped_column(BigInteger, nullable=True)
    model_version: Mapped[str | None] = mapped_column(String(128), nullable=True)
    calibration_version: Mapped[str | None] = mapped_column(String(32), nullable=True)
    __table_args__ = (Index('ix_observations_at', 'at'), Index('ix_observations_source_at', 'source_id', 'at'))


class TrackedObject(Base):
    """Fused world objects (cross-source association in the world frame) and their lifetime."""
    __tablename__ = 'tracked_objects'
    id: Mapped[str] = mapped_column(String(64), primary_key=True)
    session_id: Mapped[str | None] = mapped_column(String(64), nullable=True, index=True)
    class_name: Mapped[str] = mapped_column(String(16))
    first_seen: Mapped[datetime] = ts()
    last_seen: Mapped[datetime] = ts()
    sources: Mapped[list] = mapped_column(JSONType, default=list)
    tracks: Mapped[list] = mapped_column(JSONType, default=list)
    max_confidence: Mapped[float] = mapped_column(Float, default=0.)
    last_x: Mapped[float | None] = mapped_column(Float, nullable=True)
    last_y: Mapped[float | None] = mapped_column(Float, nullable=True)


class ZoneOccupancyHistory(Base):
    __tablename__ = 'zone_occupancy_history'
    id: Mapped[int] = mapped_column(BigId, primary_key=True, autoincrement=True)
    session_id: Mapped[str | None] = mapped_column(String(64), nullable=True)
    zone_id: Mapped[str] = mapped_column(String(64))
    state: Mapped[str] = mapped_column(String(24))
    previous_state: Mapped[str | None] = mapped_column(String(24), nullable=True)
    at: Mapped[datetime] = ts()
    sim_time: Mapped[float | None] = mapped_column(Float, nullable=True)
    confidence: Mapped[float | None] = mapped_column(Float, nullable=True)
    objects: Mapped[list] = mapped_column(JSONType, default=list)
    sources: Mapped[list] = mapped_column(JSONType, default=list)
    reason: Mapped[str | None] = mapped_column(String(128), nullable=True)
    __table_args__ = (Index('ix_occupancy_zone_at', 'zone_id', 'at'), Index('ix_occupancy_at', 'at'))


class Restriction(Base):
    __tablename__ = 'restrictions'
    id: Mapped[str] = mapped_column(String(128), primary_key=True)
    session_id: Mapped[str | None] = mapped_column(String(64), nullable=True, index=True)
    connection: Mapped[str] = mapped_column(String(96))
    source: Mapped[str] = mapped_column(String(24))
    reason: Mapped[str] = mapped_column(String(256))
    confidence: Mapped[float | None] = mapped_column(Float, nullable=True)
    status: Mapped[str] = mapped_column(String(16), index=True)
    created_at: Mapped[datetime] = ts()
    confirmed_at: Mapped[datetime] = ts()
    expires_at: Mapped[datetime | None] = ts(nullable=True)
    ended_at: Mapped[datetime | None] = ts(nullable=True)
    blocking: Mapped[list] = mapped_column(JSONType, default=list)
    zones: Mapped[list] = mapped_column(JSONType, default=list)


# ------------------------------------------------------------------ alerts
class Alert(Base):
    __tablename__ = 'alerts'
    id: Mapped[str] = mapped_column(String(36), primary_key=True)
    dedup_key: Mapped[str] = mapped_column(String(160))
    severity: Mapped[str] = mapped_column(String(12))
    type: Mapped[str] = mapped_column(String(48), index=True)
    message: Mapped[str] = mapped_column(String(512))
    entity_id: Mapped[str | None] = mapped_column(String(128), nullable=True)
    zone_id: Mapped[str | None] = mapped_column(String(64), nullable=True)
    session_id: Mapped[str | None] = mapped_column(String(64), nullable=True)
    source: Mapped[str] = mapped_column(String(32))
    confidence: Mapped[float | None] = mapped_column(Float, nullable=True)
    evidence: Mapped[list] = mapped_column(JSONType, default=list)
    status: Mapped[str] = mapped_column(String(16))
    occurrences: Mapped[int] = mapped_column(Integer, default=1)
    created_at: Mapped[datetime] = ts()
    last_occurrence_at: Mapped[datetime] = ts()
    acknowledged_by: Mapped[str | None] = mapped_column(String(64), nullable=True)
    acknowledged_at: Mapped[datetime | None] = ts(nullable=True)
    resolved_at: Mapped[datetime | None] = ts(nullable=True)
    resolution: Mapped[str | None] = mapped_column(String(256), nullable=True)
    __table_args__ = (Index('ix_alerts_status_created', 'status', 'created_at'),
                      Index('uq_alerts_open_dedup', 'dedup_key', unique=True, postgresql_where=text("status <> 'RESOLVED'"),
                            sqlite_where=text("status <> 'RESOLVED'")))


class AlertAcknowledgement(Base):
    __tablename__ = 'alert_acknowledgements'
    id: Mapped[int] = mapped_column(BigId, primary_key=True, autoincrement=True)
    alert_id: Mapped[str] = mapped_column(ForeignKey('alerts.id', ondelete='CASCADE'), index=True)
    user_id: Mapped[str | None] = mapped_column(String(36), nullable=True)
    username: Mapped[str] = mapped_column(String(64))
    at: Mapped[datetime] = ts()
    comment: Mapped[str | None] = mapped_column(String(512), nullable=True)


# ------------------------------------------------------------------ configuration (entities, sources)
class EntityConfig(Base):
    """Operator-managed configuration of twin entities (labels, metadata, activation) and sources. Geometry is
    not editable here: the compiled scene and graph stay authoritative (geometry changes go through the scene
    compiler and the graph builder)."""
    __tablename__ = 'entity_configs'
    id: Mapped[str] = mapped_column(String(64), primary_key=True)
    kind: Mapped[str] = mapped_column(String(16), index=True)  # amr | forklift | human | station | zone | camera | sensor
    label: Mapped[str] = mapped_column(String(128))
    attributes: Mapped[dict] = mapped_column(JSONType, default=dict)
    source_ids: Mapped[list] = mapped_column(JSONType, default=list)
    active: Mapped[bool] = mapped_column(Boolean, default=True)
    version: Mapped[int] = mapped_column(Integer, default=1)
    origin: Mapped[str] = mapped_column(String(16), default='scene')   # scene | operator
    updated_at: Mapped[datetime] = ts()
    updated_by: Mapped[str | None] = mapped_column(String(64), nullable=True)


class CameraSource(Base):
    __tablename__ = 'camera_sources'
    id: Mapped[str] = mapped_column(String(64), primary_key=True)
    kind: Mapped[str] = mapped_column(String(16))             # sim_fixed | sim_onboard | file | usb | rtsp | http
    label: Mapped[str] = mapped_column(String(128))
    entity_id: Mapped[str | None] = mapped_column(String(64), nullable=True)
    zone_ids: Mapped[list] = mapped_column(JSONType, default=list)
    config: Mapped[dict] = mapped_column(JSONType, default=dict)
    # Perception settings of the source (Phase 15, migration 0002): inference, rates, preview, occupancy. Empty =
    # the perception service's profile defaults. Not geometry: the scene stays authoritative for placement.
    settings: Mapped[dict] = mapped_column(JSONType, default=dict, server_default=text("'{}'"))
    active: Mapped[bool] = mapped_column(Boolean, default=True)
    version: Mapped[int] = mapped_column(Integer, default=1)
    created_at: Mapped[datetime] = ts()
    updated_at: Mapped[datetime] = ts()


class CameraCalibration(Base):
    __tablename__ = 'camera_calibrations'
    id: Mapped[int] = mapped_column(BigId, primary_key=True, autoincrement=True)
    source_id: Mapped[str] = mapped_column(ForeignKey('camera_sources.id', ondelete='CASCADE'), index=True)
    version: Mapped[str] = mapped_column(String(32))
    method: Mapped[str] = mapped_column(String(32))
    valid: Mapped[bool] = mapped_column(Boolean)
    active: Mapped[bool] = mapped_column(Boolean, default=False)
    reprojection_error_px: Mapped[float | None] = mapped_column(Float, nullable=True)
    data: Mapped[dict] = mapped_column(JSONType)
    created_at: Mapped[datetime] = ts()
    __table_args__ = (UniqueConstraint('source_id', 'version', name='uq_calibration_version'),)


class ConfigChange(Base):
    __tablename__ = 'config_changes'
    id: Mapped[int] = mapped_column(BigId, primary_key=True, autoincrement=True)
    target_type: Mapped[str] = mapped_column(String(24))
    target_id: Mapped[str] = mapped_column(String(64), index=True)
    version: Mapped[int] = mapped_column(Integer)
    change: Mapped[dict] = mapped_column(JSONType)
    actor: Mapped[str] = mapped_column(String(64))
    at: Mapped[datetime] = ts()


# ------------------------------------------------------------------ scenarios
class SimulationScenario(Base):
    __tablename__ = 'simulation_scenarios'
    id: Mapped[str] = mapped_column(String(64), primary_key=True)
    name: Mapped[str] = mapped_column(String(128))
    definition: Mapped[dict] = mapped_column(JSONType)
    definition_sha256: Mapped[str] = mapped_column(String(64))
    version: Mapped[int] = mapped_column(Integer, default=1)
    created_at: Mapped[datetime] = ts()
    updated_at: Mapped[datetime] = ts()


class SimulationRun(Base):
    __tablename__ = 'simulation_runs'
    id: Mapped[str] = mapped_column(String(64), primary_key=True)
    scenario_id: Mapped[str] = mapped_column(ForeignKey('simulation_scenarios.id'), index=True)
    variant: Mapped[str | None] = mapped_column(String(32), nullable=True)
    status: Mapped[str] = mapped_column(String(16), index=True)
    seed: Mapped[int] = mapped_column(Integer)
    config: Mapped[dict] = mapped_column(JSONType)
    isolation: Mapped[dict] = mapped_column(JSONType, default=dict)
    started_at: Mapped[datetime] = ts()
    ended_at: Mapped[datetime | None] = ts(nullable=True)
    metrics: Mapped[dict] = mapped_column(JSONType, default=dict)
    results: Mapped[dict] = mapped_column(JSONType, default=dict)
    error: Mapped[str | None] = mapped_column(Text, nullable=True)
    requested_by: Mapped[str | None] = mapped_column(String(64), nullable=True)


# ------------------------------------------------------------------ AI traceability and media
class DatasetVersion(Base):
    __tablename__ = 'dataset_versions'
    id: Mapped[str] = mapped_column(String(64), primary_key=True)
    name: Mapped[str] = mapped_column(String(128))
    manifest_sha256: Mapped[str] = mapped_column(String(64))
    manifest: Mapped[dict] = mapped_column(JSONType)
    created_at: Mapped[datetime] = ts()


class ModelVersion(Base):
    __tablename__ = 'model_versions'
    id: Mapped[str] = mapped_column(String(128), primary_key=True)
    version: Mapped[str] = mapped_column(String(64))
    architecture: Mapped[str] = mapped_column(String(32))
    checkpoint_sha256: Mapped[str] = mapped_column(String(64))
    dataset_version: Mapped[str | None] = mapped_column(String(64), nullable=True)
    training_config: Mapped[dict] = mapped_column(JSONType, default=dict)
    trained_at: Mapped[datetime | None] = ts(nullable=True)
    code_commit: Mapped[str | None] = mapped_column(String(64), nullable=True)
    metrics: Mapped[dict] = mapped_column(JSONType, default=dict)
    classes: Mapped[list] = mapped_column(JSONType, default=list)
    input_size: Mapped[int | None] = mapped_column(Integer, nullable=True)
    confidence: Mapped[float | None] = mapped_column(Float, nullable=True)
    status: Mapped[str] = mapped_column(String(16))           # registered | validated | active | retired
    activated_at: Mapped[datetime | None] = ts(nullable=True)
    checkpoint_path: Mapped[str | None] = mapped_column(String(512), nullable=True)
    artifact_key: Mapped[str | None] = mapped_column(String(256), nullable=True)
    registered_at: Mapped[datetime] = ts()


class EvaluationResult(Base):
    __tablename__ = 'evaluation_results'
    id: Mapped[int] = mapped_column(BigId, primary_key=True, autoincrement=True)
    model_id: Mapped[str] = mapped_column(ForeignKey('model_versions.id', ondelete='CASCADE'), index=True)
    dataset_id: Mapped[str | None] = mapped_column(String(64), nullable=True)
    split: Mapped[str] = mapped_column(String(16))
    kind: Mapped[str] = mapped_column(String(32))
    metrics: Mapped[dict] = mapped_column(JSONType)
    report_key: Mapped[str | None] = mapped_column(String(256), nullable=True)
    created_at: Mapped[datetime] = ts()


class MediaAsset(Base):
    __tablename__ = 'media_assets'
    id: Mapped[str] = mapped_column(String(36), primary_key=True)
    bucket: Mapped[str] = mapped_column(String(64))
    object_key: Mapped[str] = mapped_column(String(256), unique=True)
    sha256: Mapped[str] = mapped_column(String(64), index=True)
    mime: Mapped[str] = mapped_column(String(64))
    size: Mapped[int] = mapped_column(BigInteger)
    kind: Mapped[str] = mapped_column(String(32))            # alert_evidence | annotated_frame | video | dataset_manifest | report | checkpoint
    source: Mapped[str] = mapped_column(String(64))
    related_event: Mapped[str | None] = mapped_column(String(64), nullable=True)
    related_alert: Mapped[str | None] = mapped_column(String(36), nullable=True, index=True)
    related_model: Mapped[str | None] = mapped_column(String(128), nullable=True)
    access: Mapped[str] = mapped_column(String(16))          # VIEWER | OPERATOR | ADMIN (minimum role)
    created_at: Mapped[datetime] = ts(index=True)
    expires_at: Mapped[datetime | None] = ts(nullable=True)
    deleted_at: Mapped[datetime | None] = ts(nullable=True)
