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

### Phase 15: camera management and AMR vision

- `src/ops/cameraState.ts`: the camera catalogue and frame contract of the perception service (types matching
  `GET :8100/api/v1/perception/sources` and the WebSocket frame header) and the pure functions every view uses —
  connection vs inference state, `inferenceRan` (raw frames never get boxes), staleness (three periods of the source's
  rate, at least 2.5 s), overlay state (`active` / `inactive` / `none`), FPS shown only while frames are current, the
  inference button label from the backend state, layouts and per-tile stream quality, letterboxing.
- `src/ops/views/cameras.ts` + `cameraTile.ts`: grouped catalogue with thumbnails, grid layouts (1, 2, 2 × 2, 3 × 3,
  free; stored in `localStorage` `atlas.cameras.layout.v1`), one WebSocket per tile with its own quality / rate /
  on-demand inference, details panel and ADMIN settings (`PUT /api/v1/config/sources/{id}/settings`). Each tile and
  the 3D twin's vision panel expose what they drew as `data-*` attributes (frame source, frame id, `ran`, stale,
  detection count and labels), read by the browser tests.
- `src/atlas/vision/VisionView.ts`: the 3D twin's onboard-camera vision (any of the three AMRs), drawing boxes only on
  processed frames and greying them when the frame is stale.
- `src/atlas/coverage/CoverageOverlay.ts`: camera coverage overlay of the 3D twin (toggle **Cobertura das câmeras**).
- Tests: `test/cameras.test.ts` (unit); LIVE `test/phase15_cameras.browser.ts` (A–H) and
  `test/phase15_operations.browser.ts` (I–L, after a restart), with `ATLAS_P15_EVIDENCE_DIR=<dir>`.
