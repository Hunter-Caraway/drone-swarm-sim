# Planning package — index

Read in this order:

| Doc | Use it for |
|---|---|
| [`01-architecture-requirements.md`](01-architecture-requirements.md) | What to build: stack, world, roles, safety limits, envelope, exploration, GPS confidence, link-loss SM, succession, HUD, Xbox mapping, interfaces. Stable `REQ-*` ids. |
| [`02-execution-plan.md`](02-execution-plan.md) | Milestones M0–M8, work packages WP-00…WP-19, dependency graph, acceptance criteria, risk register, definition of done. |
| [`03-agent-schedule.md`](03-agent-schedule.md) | Who does what: Sonnet 5.5 (implement) → gpt-oss:20b (test) → Codex Luna (review) → Opus (decide); handoff artifacts H1–H5; batch sequencing B0–B8. |
| [`04-research-validation-checklist.md`](04-research-validation-checklist.md) | External research prerequisite. R1 received; version-specific checks pending. |
| [`research/R1-perplexity-reference.md`](research/R1-perplexity-reference.md) | Research input R1 (Perplexity via owner, 2026-11-24): sources S1–S20, adopted findings F1–F14. Citations not re-verified here. |
| [`templates/`](templates/) | H1 brief, H2 impl report, H3 test report, H4 review packet, H5 decision. |
| [`assets/hud-style-reference.png`](assets/hud-style-reference.png) | Style mood for the HUD only; build an original look. |

Batch B1 briefs: r0 + **r1 amendment** (r1 supersedes; apply both): [WP-01](../handoffs/WP-01/01-brief.r1.md), [WP-02](../handoffs/WP-02/01-brief.r1.md), [WP-03](../handoffs/WP-03/01-brief.r1.md).

Open decisions with defaults in force: doc 01 §14 (O1–O14). ADRs needed: doc 01 §15.
