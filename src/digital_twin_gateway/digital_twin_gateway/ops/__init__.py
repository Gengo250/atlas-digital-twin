"""Operational layer of the Gateway (Phases 10-12): operational database, event contract, authentication
and authorization, audit, alerts, mission history, replay snapshots, media storage, scenarios and metrics.

Separate from Mosaico (telemetry) and from the ROS runtime: nothing here blocks navigation. Writes go through
one bounded queue to a writer thread; when the database is unavailable the Gateway keeps running and records
the gap explicitly.
"""
