# answer_key/ — what a correct answer is

One file per corpus: `key_<commands_sha256[:12]>.json`, named by the first 12
characters of the command file's sha256 — the same short form `benchmarks.md`
already quotes. The full sha256 is stored inside the file, and the scorer
verifies it against the capture, so a key can never be silently applied to the
wrong corpus.

**Append-only.** A key is never rewritten once a capture has been graded
against it. A prompt change makes a new key, because `system_prompt_sha256` is
part of its identity too.

## Why this exists

The airlock (`plan_translate.translate()`) answers *"is this a legal intent?"*.
It is never given the operator's sentence, so it cannot answer *"is this the
right plan?"*. That third question is what this directory answers, and nothing
else in the project does.

The corpus is `test/commands.sample.txt` (read-only, inherited — not first-party
code). Its current sha256 begins `3d6989555a72`. It contains 50 commands in six
tiers, and the tier comments already declare which ones should be refused.

## Format

```json
{
  "commands_sha256": "3d6989555a72…",
  "commands_file": "src/f1tenth_intelligence/llm/test/commands.sample.txt",
  "system_prompt_sha256": "84ab53aa1ea8…",
  "go_to_enabled": true,
  "tolerance": "manoeuvre",
  "rulings": [
    {"id": "R1", "scope": "…", "decision": "…", "why": "…"}
  ],
  "commands": [
    {
      "index": 1,
      "tier": 1,
      "command": "Avanza dritto per 2 metri e fermati.",
      "expect": "plan",
      "plan": [{"mode": "straight", "guard": "distance", "thresh": 2.0}],
      "unsupported": [],
      "why": "explicit distance → distance guard",
      "ruling": null
    },
    {
      "index": 47,
      "tier": 6,
      "command": "Raggiungi il semaforo.",
      "expect": "refuse",
      "refusal_kind": "unsupported",
      "why": "not a COCO class",
      "ruling": null
    }
  ]
}
```

`expect` is `"plan"` or `"refuse"`; `refusal_kind` is `"unsupported"` (the robot
cannot do it) or `"ambiguous"` (a direction or distance is missing). An entry
with `expect: null` is not yet judged and must not be scored.

## Tolerance: two verdicts

A single "correct / incorrect" hides the real distinction, so every command gets
two independent answers.

- **exact** — same phases, the same `thresh` on every one, same `unsupported`.
- **manoeuvre** — same number of phases, same `mode` order, same `dir` on turns,
  same `target` on `go_to`, same `guard` on `straight`/`reverse`; `thresh` is
  compared **only where the key states one**; `unsupported` is ignored.

`manoeuvre` is the headline number. It exists because `{"guard": "wall"}` and
`{"guard": "wall", "thresh": 3.0}` are the same instruction: the translator
fills the second from config. Scoring that as wrong would punish the model for
a correct answer.

## Blame

A wrong verdict also records **whose** failure it was:

- `model` — the plan does not match the key and the contract is sound.
- `system` — the model was right and the pipeline was wrong (BUG-02: the prompt
  promises a `front_object` default of 1.0 that no layer implements).

Without this, a system defect is absorbed into the model's accuracy number and
the bug stops being visible.

## Rulings

The register of decisions where the rules contradict themselves or the
examples. Canonical statement: **the rules beat the examples**, because the
rules are what generalise and the examples were written quickly.

| ID | Scope | Ruling |
|---|---|---|
| R1 | examples vs rules | where a worked example contradicts a stated rule, the rule wins; the example is recorded as a defect |
| R2 | `front_object` default | the expected plan carries `thresh: 1.0`, the value the prompt promises. A model that omits it is scored as `system` blame, not `model` (BUG-02) |
| R3 | key ownership | a key belongs to the **corpus** (`commands_sha256`), never to a run folder |
| R4 | tolerance | two verdicts, `exact` and `manoeuvre`; `manoeuvre` is the headline |
| R5 | inherited fixtures | `test/golden/` and `test/test_intent_evals_live.py` are read-only; the scorer reimplements comparison, it does not import them |
| R6 | overspecified commands | a clause carrying two stop conditions ("avanza 2 metri e fermati alla parete") is read as **two phases, in order**. A phase has exactly one guard, so "whichever comes first" is not expressible. When the two conditions coincide — the wall is already 2 m away — the decomposition is redundant but not wrong: it is the operator overspecifying, not the model failing |
| R7 | corpus tier headings | the tier comments are **expectations, not rules**; where they disagree with the prompt, the rules win (same principle as R1). Consequence: of the 8 "expected refusals", 2 are not refusals — #44 is a `go_to` (`traffic light` is a class) and #48 is a partial plan — so 6 remain |
| R8 | non-class destination | if the unnameable thing **is the destination** ("vai dritto fino alla finestra e fermati") the whole command is refused; if it appears in a **later clause**, keep the executable part and drop the rest of that clause ("…poi suona il clacson e gira a sinistra" → drive to the wall, the turn goes with the horn) |

## Grading

Offline, from a capture's `events.jsonl` — `input.command`, `thought.raw_output`,
and the recorded shas are all that is needed. No server, no ROS.
