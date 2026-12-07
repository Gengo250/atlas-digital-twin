"""Prometheus instruments of the Gateway (one registry per application instance).

Labels are bounded by design: HTTP route templates (not raw paths), status classes, robot ids (fleet of 3),
zone states, event types and alert severities. Mission, track and event ids are never labels; they appear in
structured logs and in the operational database.
"""
from prometheus_client import CollectorRegistry, Counter, Gauge, Histogram, generate_latest, CONTENT_TYPE_LATEST

LATENCY_BUCKETS = (.005, .01, .025, .05, .1, .25, .5, 1, 2.5, 5, 10)


class GatewayMetrics:
    content_type = CONTENT_TYPE_LATEST

    def __init__(self):
        r = self.registry = CollectorRegistry(auto_describe=True)
        # HTTP / WebSocket
        self.http_requests = Counter('atlas_http_requests_total', 'HTTP requests', ['route', 'method', 'status'], registry=r)
        self.http_latency = Histogram('atlas_http_request_seconds', 'HTTP request latency', ['route', 'method'],
                                      buckets=LATENCY_BUCKETS, registry=r)
        self.ws_clients = Gauge('atlas_websocket_clients', 'Connected WebSocket clients', ['stream'], registry=r)
        self.ws_messages = Counter('atlas_websocket_messages_total', 'WebSocket messages queued to clients', ['stream'], registry=r)
        self.ws_dropped = Counter('atlas_websocket_dropped_total', 'Snapshots replaced before a slow client read them', ['stream'], registry=r)
        self.ros_connected = Gauge('atlas_ros_connected', 'ROS runtime initialised (1) or not (0)', registry=r)
        self.auth_failures = Counter('atlas_auth_failures_total', 'Rejected logins and requests', ['reason'], registry=r)
        # events / persistence
        self.events = Counter('atlas_events_total', 'Operational events emitted', ['type'], registry=r)
        self.events_duplicate = Counter('atlas_events_duplicate_total', 'Duplicate events ignored', registry=r)
        self.events_out_of_order = Counter('atlas_events_out_of_order_total', 'Events older than the newest of their source', registry=r)
        self.event_queue_depth = Gauge('atlas_event_queue_depth', 'Events waiting for broadcast', registry=r)
        self.db_available = Gauge('atlas_db_available', 'Operational database reachable', registry=r)
        self.db_queue_depth = Gauge('atlas_db_write_queue_depth', 'Writes waiting for the database', registry=r)
        self.db_insert_seconds = Histogram('atlas_db_batch_seconds', 'Write batch duration', buckets=LATENCY_BUCKETS, registry=r)
        self.db_failed = Counter('atlas_db_failed_transactions_total', 'Failed write transactions', registry=r)
        self.db_dropped = Counter('atlas_db_dropped_writes_total', 'Writes lost (queue full or retry buffer exceeded)', registry=r)
        self.db_duplicates = Counter('atlas_db_duplicate_writes_total', 'Writes refused as duplicates', registry=r)
        self.object_store_failures = Counter('atlas_object_store_failures_total', 'Object storage failures', ['operation'], registry=r)
        # navigation / fleet
        self.missions = Counter('atlas_missions_total', 'Missions by final status', ['status'], registry=r)
        self.mission_duration = Histogram('atlas_mission_duration_seconds', 'Mission duration (simulation time)',
                                          buckets=(10, 30, 60, 90, 120, 180, 240, 300, 450, 600, 900), registry=r)
        self.active_missions = Gauge('atlas_active_missions', 'Missions pending, active, recovering or waiting', registry=r)
        self.waiting_robots = Gauge('atlas_waiting_robots', 'Robots held by fleet coordination', ['reason'], registry=r)
        self.planning_seconds = Histogram('atlas_route_planning_seconds', 'Graph route computation', buckets=LATENCY_BUCKETS, registry=r)
        self.replans = Counter('atlas_replans_total', 'Route revisions by reason', ['reason'], registry=r)
        self.replan_latency = Histogram('atlas_replan_latency_seconds', 'Restriction created → new Nav2 goal accepted (wall)',
                                        buckets=LATENCY_BUCKETS, registry=r)
        self.recoveries = Counter('atlas_navigation_recoveries_total', 'Nav2 recoveries observed', ['robot'], registry=r)
        self.reservations = Gauge('atlas_active_reservations', 'Station and corridor reservations held', ['kind'], registry=r)
        self.navigation_online = Gauge('atlas_navigation_online', 'Robot navigation interlock online', ['robot'], registry=r)
        self.battery = Gauge('atlas_robot_battery_percent', 'Simulated battery state of charge', ['robot'], registry=r)
        # simulation
        self.rtf = Gauge('atlas_sim_real_time_factor', 'Lite engine real-time factor', registry=r)
        self.sim_time = Gauge('atlas_sim_time_seconds', 'Lite engine simulation time', registry=r)
        self.overruns = Gauge('atlas_sim_step_overruns', 'Engine loop deadlines missed since start', registry=r)
        self.entities = Gauge('atlas_sim_entities', 'Simulated entities', ['type'], registry=r)
        self.contacts = Counter('atlas_sim_contacts_total', 'Contact events reported by the engine', registry=r)
        # perception / occupancy
        self.observation_batches = Counter('atlas_perception_batches_total', 'Perception observation batches ingested', ['source'], registry=r)
        self.observation_rejected = Counter('atlas_perception_batches_rejected_total', 'Batches refused', ['reason'], registry=r)
        self.observation_latency = Histogram('atlas_perception_ingest_latency_seconds', 'Frame capture → Gateway ingest (wall)',
                                             buckets=LATENCY_BUCKETS, registry=r)
        self.zones = Gauge('atlas_zones', 'Monitored zones by occupancy state', ['state'], registry=r)
        self.restrictions = Gauge('atlas_restrictions_active', 'Active graph restrictions', ['source'], registry=r)
        self.fused_objects = Gauge('atlas_fused_objects', 'World objects fused from camera tracks', ['class_name'], registry=r)
        self.alerts_open = Gauge('atlas_alerts_open', 'Open or acknowledged alerts', ['severity'], registry=r)
        self.alerts_created = Counter('atlas_alerts_created_total', 'Alerts created', ['type'], registry=r)

    def render(self):
        return generate_latest(self.registry)
