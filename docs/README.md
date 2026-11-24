# Planning package — index

Read in this order:

| Doc | Use it for |
|---|---|
| [`01-architecture-requirements.md`](01-architecture-requirements.md) | What to build: stack, world, roles, safety limits, envelope, exploration, GPS confidence, link-loss SM, succession, HUD, Xbox mapping, interfaces. Stable `REQ-*` ids. |
| [`02-execution-plan.md`](02-execution-plan.md) | Milestones M0–M8, work packages WP-00…WP-19, dependency graph, acceptance criteria, risk register, definition of done. |
| [`03-agent-schedule.md`](03-agent-schedule.md) | Who does what: Sonnet 5.5 (implement) → gpt-oss:20b (test) → Codex Luna (review) → Opus (decide); handoff artifacts H1–H5; batch sequencing B0–B8. |
| [`04-research-validation-checklist.md`](04-research-validation-checklist.md) | External (Perplexity) research prerequisite. **Not yet performed.** |
| [`templates/`](templates/) | H1 brief, H2 impl report, H3 test report, H4 review packet, H5 decision. |
| [`assets/hud-style-reference.png`](assets/hud-style-reference.png) | Style mood for the HUD only; build an original look. |

Ready-to-dispatch briefs for batch B1: [`../handoffs/WP-01`](../handoffs/WP-01/01-brief.md), [`WP-02`](../handoffs/WP-02/01-brief.md), [`WP-03`](../handoffs/WP-03/01-brief.md).

Open decisions marked **[default; confirm]** in doc 01: leader↔operator loss behaviour (§9.2), mode after succession (REQ-SUC-6), proposed stick/button mapping (REQ-PAD-4/5).
