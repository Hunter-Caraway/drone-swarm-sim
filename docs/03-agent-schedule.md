# 03 — Multi-Agent Development Schedule

How work packages from [`02-execution-plan.md`](02-execution-plan.md) flow through agents, what each agent hands off, and in what order batches run.

## 1. Roles and models

| Stage | Agent | Model / settings | Does | Must not |
|---|---|---|---|---|
| S0 Orchestrate | Orchestrator | **Claude Opus** (this thread's parent) | Writes task briefs, sequences batches, merges, decides on review packets, updates docs 01/02 | Implement large WPs itself |
| S1 Implement | Implementer | **Claude Sonnet 5.5**, effort **medium** | Implements one WP on its own branch/worktree, adds tests, writes impl report + exact test commands | Touch packages outside the brief's file scope; change `swarm_interfaces` without brief permission; add excluded functionality |
| S2 Test | Test runner | **Claude Sonnet 5.5** (was Ollama gpt-oss:20b; owner decision 2026-11-24, local model looped on simple steps) | Runs the brief's test script verbatim in the container, captures exit codes + logs, fills test report | Edit code, "fix" failures, rerun selectively to get green, interpret beyond pass/fail per AC |
| S3 Review | Reviewer | **Claude Opus 5.5**, effort **high** (was Codex Luna medium; owner decision 2026-11-24, Codex usage exhausted) | Independent review of diff + raw test logs; re-derives AC verdicts; writes feedback packet to Opus | Edit code; accept the tester's summary without checking logs |
| S4 Decide | Orchestrator | Claude Opus | ACCEPT → merge; REVISE → revision brief to S1; BLOCKED → escalate to user | — |

Dispatch notes:
- Sonnet 5.5 runs via native subagent (same provider) or `delegate_task` when worktree isolation is needed (it is, for parallel WPs). Ollama and Codex run via `delegate_task` with `target.options` for model/effort. Call `orchestrator_capabilities` once before the first dispatch and confirm `gpt-oss:20b` and Codex Luna are available; if not, **stop and tell the user** — do not substitute models.
- `gpt-oss:20b` has a small context: give it only the brief's §Test Commands, the script path, and the report template. Never the whole doc set.
- Perplexity is **not available** in this workspace. Local Vane (`scripts/research/vane_query.py`, AGENTS.md rule 7) is the fact-check aid; owner-supplied research remains an input. First input received: [`research/R1-perplexity-reference.md`](research/R1-perplexity-reference.md).
- Reviewer (Opus 5.5 high; Codex Luna originally) also checks basis tags: a new default must be tagged `[ENG]`/`[OPEN]`, never presented as research-established.

## 2. Per-WP pipeline and handoff artifacts

All artifacts live in `handoffs/<WP-ID>/` on the WP branch and are merged with the code. Templates: [`templates/`](templates/).

```
Opus ──01-brief.md──► Sonnet 5.5 ──02-impl-report.md + code + scripts/test_wp.sh──►
gpt-oss:20b ──03-test-report.md + logs/──► Opus reviewer ──04-review-packet.md──► Opus ──05-decision.md
                                                                                  │ REVISE (≤2 loops)
                                                                                  └──► 01-brief.rN.md ─► Sonnet …
```

| # | Artifact | Producer → Consumer | Required content |
|---|---|---|---|
| H1 | `01-brief.md` | Opus → Sonnet | WP id, goal, REQ ids, file scope (allowed paths), interfaces used, ACs, test commands skeleton, exclusions reminder, branch name |
| H2 | `02-impl-report.md` | Sonnet → tester, reviewer | What changed (paths), design notes, deviations from brief (with REQ ids), known gaps, **exact** test commands, expected outputs per AC |
| H2b | `scripts/test_wp.sh <WP-ID>` entry | Sonnet → tester | Non-interactive, idempotent, exits non-zero on any AC failure, writes `handoffs/<WP>/logs/*.log` + `results.json` |
| H3 | `03-test-report.md` + `logs/` + `results.json` | gpt-oss → Codex | Commands run (verbatim), environment (image digest, git SHA), per-AC PASS/FAIL/NOT-RUN with log line refs, raw anomalies; no fixes |
| H4 | `04-review-packet.md` | Codex → Opus | Verdict ACCEPT/REVISE/BLOCKED, AC matrix (tester vs reviewer), findings (severity, file:line, REQ id), scope/exclusion/vocabulary check, test adequacy gaps, recommended revision items |
| H5 | `05-decision.md` | Opus → all | Decision, rationale, follow-ups, doc updates made, merge SHA |

Rules:
- One WP = one branch `wp/<NN>-<slug>` (worktree isolation for parallel batches).
- A stage only starts when its input artifact exists and is committed on the WP branch.
- REVISE loops: max 2; a 3rd failure escalates to the user with the review packets.
- Interface changes discovered mid-WP: implementer stops, notes it in H2 "Deviations"; Opus issues a WP-02 amendment brief before continuing.

## 3. Batch sequencing

Concurrency cap: **3 implementers** at a time, disjoint file scopes. Testing runs sequentially (one sim per host). Reviews may run in parallel.

| Batch | WPs (parallel) | Gate to start | Notes |
|---|---|---|---|
| B0 | WP-00 (Opus + user) | — | Research input R1 **received** (Perplexity, 2026-11-24; citations not re-verified here). Remaining: version-specific checks (doc 04) + ADR-1..10. |
| **B1** | **WP-01, WP-02, WP-03** — dispatch **brief r1** | B0 started; provisional pins accepted for WP-01 | Disjoint scopes: `docker/ scripts/` · `src/swarm_interfaces/` · `src/swarm_world/`. r1 supersedes r0 (doc 01 v0.2). |
| B2 | WP-04, WP-05, WP-06 | WP-01 + WP-02 ACCEPT (WP-03 for WP-04) | WP-05/06 use mocks |
| B2b | WP-22 | WP-03 + WP-04 ACCEPT | Eval recorder early so later ACs can compare with truth |
| B3 | WP-07, WP-08, WP-10 | WP-04 + WP-05 ACCEPT | WP-10 early per R1 sequence (Manual Leader/deadman before autonomy) |
| B4 | WP-20 → WP-09, WP-12 | WP-07 ACCEPT | WP-09 needs WP-20 |
| B5 | WP-11 → WP-21 | WP-09 + WP-08 ACCEPT | Planner consumes map |
| B6 | WP-13 → WP-14 | WP-21 + WP-12 + WP-22 ACCEPT | Sequential |
| B7 | WP-15, WP-16 | WP-14 ACCEPT | Scopes: `swarm_agent` (15) · `swarm_authority` (16) |
| B8 | WP-17 → WP-18 | WP-06, WP-10, WP-15, WP-16 ACCEPT | E2E last |
| B9 | WP-19 | WP-18 ACCEPT | |

Testing queue per batch: tester runs WPs in brief-id order; each test run starts from `scripts/sim down && scripts/sim up` clean state.

## 4. Brief-writing checklist for Opus
- [ ] Cite REQ ids and copy the ACs verbatim from doc 02.
- [ ] List allowed paths; everything else read-only.
- [ ] Name the interfaces (from `swarm_interfaces`) the WP consumes/produces.
- [ ] Include the exclusions block (EXC-1..4, REQ-TERM-1).
- [ ] Include the test command skeleton the implementer must make real.
- [ ] State model + effort for each stage (Sonnet 5.5 medium → gpt-oss:20b → Opus 5.5 high reviewer).

## 5. Reviewer checklist (Opus 5.5 high)
- [ ] Re-derive each AC verdict from raw logs, not from the tester's summary.
- [ ] Spot-check every `[OPEN]` fact the implementer could not verify via Vane against primary docs; list confirmed/refuted in the packet.
- [ ] Diff stays inside the brief's file scope.
- [ ] Safety: no motion path bypasses `swarm_safety`; no direct PX4 access outside the adapter.
- [ ] Exclusions EXC-1..4 respected; vocabulary grep clean.
- [ ] Tests would fail if the feature were broken (spot-check at least one).
- [ ] Params documented; defaults match doc 01 or deviation recorded.
