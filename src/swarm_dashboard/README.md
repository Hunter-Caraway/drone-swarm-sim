# swarm_dashboard (WP-06 skeleton)
Browser HUD driven by mock data. Only output: `OperatorRequest` → `/operator/request` (stub gateway). See `handoffs/WP-06/02-impl-report.md`.
Dev: `npm install && node build.mjs && python3 -m http.server -d public` after copying `dist/app.js` next to `public/index.html`; `?n=12` for 12 vehicles.
Tests: `scripts/test_wp.sh WP-06` from repo root.
