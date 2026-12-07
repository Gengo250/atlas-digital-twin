"""Operational settings from the environment (TWIN_OPS_*, TWIN_DATABASE_URL, TWIN_AUTH_MODE, ...).

Secrets (database password, service token, object-store keys) come only from the environment (an untracked
.env file written by ``infrastructure/atlas.sh init``); nothing here has a production default.
"""
import os
from typing import Literal
from pydantic import BaseModel, ConfigDict, Field, SecretStr


class OccupancyConfig(BaseModel):
    """Spatial occupancy thresholds (Phase 9). Times are seconds of the occupancy clock (simulation time in the
    lite twin). Defaults were chosen for 3 FPS sources; see PHASE_9_PERCEPTION_INTEGRATION.md."""
    model_config = ConfigDict(extra='forbid', frozen=True)
    min_confidence: float = Field(default=.4, ge=0, le=1)
    min_observations: int = Field(default=3, ge=1)
    occupancy_confirm_s: float = Field(default=1.0, ge=0)
    blockage_confirm_s: float = Field(default=4.0, ge=0)        # static object present this long → BLOCKED
    person_block_s: float = Field(default=45.0, ge=0)           # person/forklift stationary this long → BLOCKED
    temporary_block_s: float = Field(default=8.0, ge=0)         # person/forklift stationary → TEMPORARILY_BLOCKED
    clearance_confirm_s: float = Field(default=3.0, ge=0)       # zone observed free this long → cleared
    observation_expiry_s: float = Field(default=3.0, gt=0)      # no coverage this long → STALE
    restriction_expiry_s: float = Field(default=120.0, gt=0)    # unconfirmed visual restriction expires
    max_sigma_m: float = Field(default=1.2, gt=0)
    min_coverage: float = Field(default=.3, ge=0, le=1)
    full_coverage: float = Field(default=.9, ge=0, le=1)          # below: zone reported with partial coverage (blind spots)
    stationary_speed: float = Field(default=.15, ge=0)          # m/s; below: stationary
    association_gate_m: float = Field(default=1.2, gt=0)        # cross-source association distance
    track_expiry_s: float = Field(default=2.5, gt=0)            # fused object dropped after this without evidence
    # A person, forklift or robot this close to a blocking static object may hide it from the camera: missing
    # detections then are not observed absence (F12.14) and the object is kept under the no-coverage rule.
    occlusion_guard_m: float = Field(default=2.0, ge=0)
    replan_cooldown_s: float = Field(default=5.0, ge=0)


class OpsSettings(BaseModel):
    model_config = ConfigDict(extra='forbid', frozen=True)
    database_url: SecretStr | None = None
    database_pool_size: int = Field(default=5, ge=1, le=50)
    auth_mode: Literal['required', 'disabled'] = 'required'
    service_token: SecretStr | None = None
    cookie_name: str = 'atlas_session'
    cookie_secure: bool = False
    session_ttl_s: float = Field(default=8*3600, gt=60)
    session_idle_s: float = Field(default=3600, gt=60)
    login_max_failures: int = Field(default=5, ge=1)
    login_window_s: float = Field(default=900, gt=0)
    login_lockout_s: float = Field(default=300, gt=0)
    write_queue_size: int = Field(default=20000, ge=100)
    retry_buffer: int = Field(default=5000, ge=0)
    snapshot_hz: float = Field(default=2.0, gt=0, le=10)
    observation_sample_s: float = Field(default=1.0, gt=0)
    retention_days_snapshots: float = Field(default=14, gt=0)
    retention_days_events: float = Field(default=90, gt=0)
    retention_days_observations: float = Field(default=7, gt=0)
    object_store_endpoint: str | None = None          # host:port of an S3-compatible store (MinIO)
    object_store_access_key: SecretStr | None = None
    object_store_secret_key: SecretStr | None = None
    object_store_bucket: str = 'atlas-media'
    object_store_secure: bool = False
    media_quota_bytes: int = Field(default=2*1024**3, gt=0)
    media_max_upload_bytes: int = Field(default=200*1024**2, gt=0)
    media_retention_days: float = Field(default=30, gt=0)
    perception_url: str = 'http://127.0.0.1:8100'
    perception_mode: Literal['telemetry', 'visual', 'combined'] = 'combined'
    occupancy: OccupancyConfig = OccupancyConfig()
    alert_suppress_s: float = Field(default=60, ge=0)        # repeated occurrences within this only bump the count
    alert_rate_per_min: int = Field(default=30, ge=1)        # new alerts per minute (excess counted, not created)
    battery_low_pct: float = Field(default=25, ge=0, le=100)
    battery_critical_pct: float = Field(default=10, ge=0, le=100)
    battery_refuse_missions_below_pct: float | None = None   # None: battery never refuses a mission
    excessive_wait_s: float = Field(default=90, gt=0)
    scenario_domain_id: int = Field(default=57, ge=1, le=232)
    scenario_gateway_port: int = Field(default=8010, ge=1, le=65535)
    scenario_max_parallel: int = Field(default=1, ge=1, le=2)
    session_kind: Literal['live', 'scenario'] = 'live'
    scenario_run_id: str | None = None
    # Communication-failure injection (acceptance scenario G). None: allowed only in scenario sessions or when
    # ATLAS_ENVIRONMENT=development; never enabled by default in any other deployment.
    fault_injection: bool | None = None

    @property
    def fault_injection_allowed(self):
        if self.fault_injection is not None:
            return self.fault_injection
        return self.session_kind == 'scenario' or os.environ.get('ATLAS_ENVIRONMENT') == 'development'

    @property
    def db_configured(self):
        return self.database_url is not None and bool(self.database_url.get_secret_value())

    @classmethod
    def from_env(cls, environ=None):
        env = os.environ if environ is None else environ
        values = {}
        names = {'database_url': 'TWIN_DATABASE_URL', 'auth_mode': 'TWIN_AUTH_MODE', 'service_token': 'TWIN_SERVICE_TOKEN',
                 'object_store_endpoint': 'TWIN_OBJECT_STORE_ENDPOINT', 'object_store_access_key': 'TWIN_OBJECT_STORE_ACCESS_KEY',
                 'object_store_secret_key': 'TWIN_OBJECT_STORE_SECRET_KEY', 'perception_url': 'TWIN_PERCEPTION_URL',
                 'session_kind': 'TWIN_SESSION_KIND', 'scenario_run_id': 'TWIN_SCENARIO_RUN_ID'}
        for field in cls.model_fields:
            key = names.get(field, 'TWIN_OPS_'+field.upper())
            if key in env and env[key] != '':
                values[field] = env[key]
        if 'TWIN_OPS_OCCUPANCY' in env:
            import json
            values['occupancy'] = json.loads(env['TWIN_OPS_OCCUPANCY'])
        return cls(**values)
