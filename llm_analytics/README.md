# llm_analytics/ — the LLM-to-action work

Everything about the natural-language → mission pipeline that is **not code**: the plan,
the evidence, the instrument manual, and the flow. The code is
`src/f1tenth_intelligence/llm/`; the agent's short-term state is `memory-bank/`; the
repo-wide filing system is `../structure.md`.

| File | Answers | How it changes |
|---|---|---|
| `planner.md` | *What am I doing, and why is it like this?* — backlog, open decisions, bugs + rulings | re-ordered every session |
| `planner_log.md` | *What happened, in order?* — one entry per session | **append-only, never edited** |
| `benchmarks.md` | *What did each run measure, and what does it mean?* — the thesis ledger | **append-only** |
| `pipeline.md` | *How does a command become a mission?* — the chain, the two gates, the vocabulary | when the pipeline changes |
| `instrument.md` | *How do I run `llm_analytics` and read its output?* — modes, metrics, capability table | when the tool changes |

## The three homes, and why

- `src/f1tenth_intelligence/llm/{README,memory}.md` — **the code**: topology, parameter
  routing, hardcoded values, the drift register. These describe what the code *is*.
- **this folder** — **the experiment**: the plan, the evidence, the instrument manual.
  These describe what was *tried*.
- `memory-bank/` — **the agent's state**: the index, recent progress, the active task.

Package docs win on "how does it work"; this folder wins on "what did we do and why";
`analytics_runs/` wins on any number.

## The work in one paragraph

An Italian command becomes an intent JSON (the model authors it), the validator — "the
airlock" — accepts or rejects it, and the translator turns it into a mission, inventing
nothing. The airlock answers *"is this legal?"*; it never sees the command, so it cannot
answer *"is this the right plan?"*. That third question is measured by
`analytics_runs/answer_key/` and `scripts/score_capture.py`: on the 50-command corpus,
Qwen 37/50 and Llama 27/50 correct — against an airlock that scores them 43 vs 41.

## Reading order for a newcomer

1. `pipeline.md` — what the system does.
2. `instrument.md` — how it is measured.
3. `benchmarks.md` §4.5 — what has been measured.
4. `planner.md` §1 — what is not done yet.
