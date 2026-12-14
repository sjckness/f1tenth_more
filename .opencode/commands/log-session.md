---
description: Write the session bookkeeping (no git writes — the human commits)
---

Close this session. Follow `.clinerules` §QUEUE, BRIEFS, REPORTS and the Session
bookkeeping checklist in `AGENTS.md`.

Write, never rewrite:
- `llm_analytics/planner.md` — the row's `Status` / `Evidence`;
- `llm_analytics/planner_log.md` — one dated entry, newest first, naming the
  code commit's sha;
- `llm_analytics/benchmarks.md` — only if a run happened;
- `changelog.md` — one dated line;
- `memory-bank/progress.md` — one bullet, newest first (keep the last 10);
- `memory-bank/active-task.md` — the next step, or `Status: Idle`;
- `memory-bank/01-index.md` — only if new files or directories appeared.

Do NOT run git add/commit/push: the human reviews and commits. If no code
commit exists yet, write what can be written and say which items are waiting
for the sha.
