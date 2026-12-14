---
description: Audit a task — gate, report claims, diff scope, paperwork (read-only)
agent: auditor
subagent: true
---

Audit task $1.

Follow the checklist in your agent instructions. The task ID is the planner
row (`NEXT-06`, `BUG-01`, …); if it is empty, audit the uncommitted change and
call it `adhoc-<today>`.

Write `memory-bank/audit/<ID>.md`, then reply with the verdict, the failing
items, and what is still pending.
