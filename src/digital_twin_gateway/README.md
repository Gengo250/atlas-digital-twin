# Digital Twin Gateway

Read-only ROS 2 Jazzy telemetry via FastAPI. See
[development](../../docs/guides/development.md),
[architecture](../../docs/architecture.md) and
[protocol](../../docs/reference/protocol.md).

Build with the documented isolated Python 3.12 environment so the ROS executable
uses its dependencies. Start with `ros2 run digital_twin_gateway gateway`, or
`ros2 launch digital_twin_gateway digital_twin.launch.py scenario:=normal`.
No browser is required; missing telemetry produces null poses and availability
states. All interfaces are read-only and bind to 127.0.0.1 by default.

## MVP (phases 9–14)

The Gateway is no longer read-only. It accepts authenticated missions, obstacles, restrictions, perception
observations and administration commands, and it hosts the operations layer (`digital_twin_gateway/ops/`):
PostgreSQL persistence through an asynchronous writer, events, alerts, authentication and RBAC, history and replay,
isolated scenarios, metrics and readiness. Started by `infrastructure/atlas.sh start` (lite engine, three Nav2
stacks and the Gateway). Configuration: `TWIN_*` (`config.py`) and `TWIN_OPS_*` (`ops/settings.py`). Operational
CLI: `infrastructure/atlas.sh cli`. API: `shared/schemas/gateway.openapi.json` (regenerate with
`scripts/export_openapi.py`). Design: [perception](../../docs/subsystems/perception.md), [operations](../../docs/subsystems/operations.md), [fleet traffic](../../docs/subsystems/fleet-traffic.md).
