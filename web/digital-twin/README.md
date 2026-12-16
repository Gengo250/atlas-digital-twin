# Digital twin web

Vite + TypeScript (Node ≥ 22.12) application with three pages:

- `/` (`index.html`, `src/atlas/`): the ATLAS 3D twin. **LIVE ROS** renders the Gateway's world state (validated
  against `shared/schemas/world-state.v1.schema.json`); `?mode=demo` runs a browser-side demo with no backend.
  Rendering uses Three.js with the ATLAS instanced shaders.
- `/ops.html` (`src/ops/`): the operations console, described below.
- `/camera.html` (`src/camera/`): the render worker the perception service drives in headless Chromium. It loads the
  production bundle from `dist/`.

`npm ci`, then `npm run dev` (http://127.0.0.1:5173), `npm test` (Vitest), `npm run build` (schema type drift check,
strict TypeScript, production bundle). Endpoints: [.env.example](.env.example). Browser tests (`test/*.browser.ts`,
`npm run test:browser`) need the running stack; see [development](../../docs/guides/development.md).

Colours: `src/theme/tokens.css` (CSS custom properties) and `src/theme/palette.ts` (canvas). Graphite neutrals, one
blue for interaction, status colours only for state. The 3D scene keeps its own colours because the perception model
was trained on its renders.

## Operations console (MVP, phases 9–14)

`ops.html` (`src/ops/`) is the authenticated operations console in Portuguese: Operação (map, AMRs with simulated
battery, missions, zones, restrictions), Câmeras (fixed and onboard streams with detections and world estimates),
Alertas (acknowledgement), Histórico (events, missions, CSV/JSON export), Replay (stored sessions, 0.5×–10×),
Simulação (isolated scenarios), Indicadores and Administração (users, audit, models, perception mode). Login uses
the Gateway's HttpOnly session cookie; permissions follow the user's role. `index.html` (the 3D twin) and
`camera.html` (the render worker used by the perception service) validate every world state against
`shared/schemas/world-state.v1.schema.json`. After a contract change run `npm run generate:types` and
`npm run build`, then restart the perception service; the worker loads `dist/`. Browser E2E (30 steps):
`infrastructure/atlas.sh e2e`. User guide: [docs/guides/user-guide.md](../../docs/guides/user-guide.md).

### Camera management and AMR vision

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
