# Digital Twin web

`/` is the ATLAS twin (Phase 6): **LIVE ROS** renders the backend world-state v1 of the lite engine
(`ros2 launch amr_lite_sim lite_navigation.launch.py`); `?mode=demo` runs the ATLAS prototype's
browser-side demo. Rendering uses Three.js with the ATLAS instanced shaders. See
[Phase 6 runtime](../../docs/digital-twin/PHASE_6_LITE_RUNTIME.md). `/diagnostics.html` is the
Phase 5 diagnostics page described below, unchanged.

Lightweight TypeScript + Vite application using the native browser WebSocket API.

Use Node >=22.12, then `npm ci`, `npm run dev` and open http://127.0.0.1:5173.
See [.env.example](.env.example) for endpoints. The page works with no backend and
never generates fake telemetry. It shows last known values explicitly after a
connection loss. Backend payloads are validated against the shared JSON Schemas;
TypeScript types are generated with `npm run generate:types`.

`npm test` runs client/protocol tests; `npm run build` checks schema type drift,
strict TypeScript and production bundling. `npm run test:browser` requires a running
Vite server. For real Gazebo → browser validation, use the Python harness documented
in [development](../../docs/digital-twin/DEVELOPMENT.md). It also validates motion,
multiple clients, network loss/reconnection and shutdown.

## Operations console (MVP, phases 9–14)

`ops.html` (`src/ops/`) is the authenticated operations console in Portuguese: Operação (map, AMRs with simulated
battery, missions, zones, restrictions), Câmeras (fixed and onboard streams with detections and world estimates),
Alertas (acknowledgement), Histórico (events, missions, CSV/JSON export), Replay (stored sessions, 0.5×–10×),
Simulação (isolated scenarios), Indicadores and Administração (users, audit, models, perception mode). Login uses
the Gateway's HttpOnly session cookie; permissions follow the user's role. `index.html` (the 3D twin) and
`camera.html` (the render worker used by the perception service) validate every world state against
`shared/schemas/world-state.v1.schema.json`. After a contract change run `npm run generate:types` and
`npm run build`, then restart the perception service; the worker loads `dist/`. Browser E2E (30 steps):
`infrastructure/atlas.sh e2e`. User guide: `docs/digital-twin/USER_GUIDE.md`.
