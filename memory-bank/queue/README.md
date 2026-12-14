# queue/ — one task, one brief, one report

The working directory for "an agent ran a task". It is not a scheduler and not a
backlog: the backlog lives in `llm_analytics/planner.md` §1, and the ID is that
row's ID (`NEXT-06`, `BUG-01`, `D-A`, or a dated slug `YYYY-MM-DD-<slug>` for a
true one-off; a task with no row gets a row first).

```
queue/
  <ID>.md            the brief   -- written BEFORE any code is touched
  <ID>.report.md     the handover -- written when the work stops, always
```

## The brief (`<ID>.md`)

Written by the agent from the planner row, before it changes anything. If the
row's `Done when` is ambiguous, the agent stops and asks instead of guessing.

```markdown
# NEXT-06 — brief

- Row: `llm_analytics/planner.md` §1 NEXT-06
- Acceptance: <verbatim copy of the row's Done when>
- May touch: <paths>
- Must not touch: prompts/*, analytics_runs/**, stack_params.yaml, git history
- Out of scope: <what a reasonable person might also fix here, and must not>
```

## The report (`<ID>.report.md`)

Written by the implementer when the work stops — **also when it failed**; a
failed report is the most useful one. It is the file the reviewer reads before
the diff.

The one rule that keeps it honest: **a claim is a quoted command with its
result, never an adjective.**

- not a claim: "tests pass"
- claim: `scripts/colcon_build.sh test --packages-select llm` → `341 passed, 25 skipped`

```markdown
# <ID> — report

- Task: <ID>. Brief: `memory-bank/queue/<ID>.md`
- Date: YYYY-MM-DD
- Tree at start: HEAD <sha>, <clean | dirty: files>
- Outcome: done | partial | blocked | abandoned
- check.sh: N passed, M failed, K warnings

## What changed
- `path` — one line: what and why.

## Commands run
- `command` → exit 0 / result line quoted from the output

## Not done / assumed / unverified
- what was assumed, skipped, or could not be checked here

## Open questions
- questions for the reviewer, and follow-ups that deserve their own planner row

## Suggested commit message
<test>
```

## Lifetimes — report vs. log

| | report | planner_log.md / benchmarks.md |
|---|---|---|
| what | what happened in this session | what the project decided and measured |
| who | the implementer | the integration pass, once |
| editable | superseded by a later report; git keeps the old one | **append-only**, never rewritten |
| role | **input** to the log entry | the record |

The report is never a replacement for the log, and the log is never a dump of
the report. The integration pass distils one into the other.

## The loop

1. human: "do NEXT-06" (a row in `planner.md`)
2. agent: writes `<ID>.md`, implements, runs `scripts/check.sh`, writes
   `<ID>.report.md`, **stops**. No git writes (see `.clinerules`).
3. human: reads the report, runs `scripts/check.sh`, reads the diff, commits
   the code (sha `S`).
4. agent, asked: integration pass — planner row → `Done` + evidence naming
   `S`, `planner_log.md` entry, changelog line, progress bullet, package
   `README.md`/`memory.md` if a contract changed, `benchmarks.md` only if a
   run happened. Human commits that as the second commit.
5. `scripts/check.sh` is the gate at every step; its output is quoted in the
   report.
