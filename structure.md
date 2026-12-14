# structure.md

How this project is organised and how I work on it with the coding agent.

Not the LLM pipeline (→ `llm_analytics/pipeline.md`), not the rules (→ `AGENTS.md`,
`.clinerules`), not the code map (→ `memory-bank/01-index.md`). This is the
filing system, written for a human, and it is deliberately short. If it ever
disagrees with `AGENTS.md`, `AGENTS.md` wins.

## Agent setup

| File | What it is |
|---|---|
| `AGENTS.md` | rules and gotchas; loaded automatically at every session start |
| `.clinerules` | working protocol (memory-bank order, analytics run rules); loaded via `opencode.json` |
| `opencode.json` | `instructions: [".clinerules"]` — makes the protocol active instead of remembered |
| `.opencode/commands/log-session.md` | `/log-session`, the closing ritual |

- **Plan mode** — read, search, discuss. No file changes. Use it while the
  design is still moving, so nothing is half-written when the design changes.
- **Build mode** — implement, run tests, edit files.

## Where things live

| Path | What |
|---|---|
| `src/f1tenth_intelligence/llm/analytics_runs/<date>-<label>/` | one folder per run: capture, prompt, input, report |
| `.../analytics_runs/answer_key/` | what a correct answer is, one file per corpus sha |
| `memory-bank/` | short-term state: index, progress, active task, architecture, decisions |
| `memory-bank/queue/` | one brief + one report per task, ID = the planner row; convention in its `README.md` |
| `llm_analytics/` | the experiment: plan, log, evidence, instrument manual, pipeline — see its own `README.md` |
| `llm_analytics/planner.md` | the living plan: backlog, open decisions, bugs + rulings |
| `llm_analytics/planner_log.md` | the log — one entry per session, append-only |
| `llm_analytics/instrument.md` | how to run `llm_analytics` and read its output |
| `scripts/analytics.sh` | the only way to start the server, run a sweep, or grade a capture |
| `scripts/score_capture.py` | grades a capture against the answer key, offline |

Three homes, deliberately: `src/f1tenth_intelligence/llm/{README,memory}.md` describe the
**code**, `llm_analytics/` documents the **experiment**, and `memory-bank/` holds the
**agent's state**. A fact about how the code behaves belongs in the package; a fact about
what was tried belongs in `llm_analytics/`.

## When I write what

| Trigger | Files |
|---|---|
| a run happened | `llm_analytics/benchmarks.md` + the capture folder |
| something built or changed | `llm_analytics/planner_log.md` |
| a real design decision | `llm_analytics/planner.md` §2, `memory-bank/03-decision-log.md` |
| every session | `changelog.md`, `memory-bank/progress.md`, `active-task.md` |
| a new file or folder | `memory-bank/01-index.md` |

## Closing a session

`/log-session` updates `llm_analytics/planner_log.md`, `llm_analytics/benchmarks.md` if a run happened,
`changelog.md` and the memory bank; then commits the code, then a second
commit for the bookkeeping that names the code sha.

**Append-only, never rewritten:** `llm_analytics/planner_log.md`, `llm_analytics/benchmarks.md`,
`analytics_runs/`, `answer_key/`.
**Working memory, pruned on purpose:** `progress.md`, `active-task.md`.
The difference is that the first group cannot be reconstructed, and git
history already covers the second.
