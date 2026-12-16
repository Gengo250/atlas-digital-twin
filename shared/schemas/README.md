# Wire contracts

The JSON Schemas (2020-12) and OpenAPI documents in this folder are the public contracts of the Gateway and the
perception service. They are generated from the Pydantic models; never edit them by hand. What each interface does is
explained in the [protocol reference](../../docs/reference/protocol.md).

| File | Contract | Used by |
|---|---|---|
| `world-state.v1.schema.json` | the world-state stream (`/ws/v1/world`, `GET /api/v1/world`) | twin, console, render worker (browser types generated in `web/digital-twin/src/core/types`) |
| `command-result.v1.schema.json` | result of missions and obstacle commands | twin, console (generated types) |
| `operational-event.v1.schema.json` | events stored in PostgreSQL, served by `/api/v1/events/recent` and `/api/v1/history/events` | console |
| `navigation-status.v1.schema.json` | `GET /api/v1/navigation` (per-robot Nav2 status) | API clients and tests |
| `route-graph.v1.schema.json`, `route-status.v1.schema.json` | legacy warehouse graph and standalone route-executor status | not used by the current web app |
| `twin-state.schema.json`, `twin-state-v2.schema.json`, `connection-status.schema.json`, `warehouse-scene.schema.json` | legacy odometry-only twin streams and scene | not used by the current web app |
| `gateway.openapi.json` | every Gateway REST route | reference; also served live at `/openapi.json` and `/docs` |
| `perception.openapi.json` | the perception service API | reference; the console's camera types are checked against it |

## Regenerating

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
.venv/bin/python src/digital_twin_gateway/scripts/export_schemas.py    # JSON Schemas
.venv/bin/python src/digital_twin_gateway/scripts/export_openapi.py    # gateway.openapi.json
(cd vision && uv run python scripts/export_openapi.py)                 # perception.openapi.json
(cd web/digital-twin && npm run generate:types && npm run build)       # browser types and bundle
```

Drift is caught by tests: `export_schemas.py --check`, `test_committed_schemas_match_models` and
`test_committed_openapi_matches_routes` in the Gateway suite, `vision/tests/test_camera_management.py` for the
perception document, and `npm run check:types` in the web project.

Readers are strict: unknown properties and unsupported versions are rejected, so a contract change must be made on
both ends at once. After a world-state change, restart the perception service: its render worker drops states that do
not match the schema.
