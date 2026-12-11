"""Tests for scripts/score_capture.py, the answer-key grader.

Pure functions and tmp_path: no ROS, no server, no llm_analytics import.

The three that matter most:

- test_manoeuvre_ignores_a_thresh_the_key_omits — the translator fills wall
  thresholds from config, so scoring `{"guard":"wall"}` against
  `{"guard":"wall","thresh":3.0}` as wrong would punish a correct answer.
- test_a_refusal_must_name_something — an empty plan with an empty
  `unsupported` is a give-up, not a refusal.
- test_the_promised_front_object_default_blames_the_system — BUG-02 must land
  on `system`, or a pipeline defect disappears into the model's accuracy.

Run:
    pytest scripts/test_score_capture.py
"""

import importlib.util
import json
import os

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))


def _load():
    spec = importlib.util.spec_from_file_location(
        'score_capture', os.path.join(HERE, 'score_capture.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


sc = _load()


def S(guard, thresh=None):
    phase = {'mode': 'straight', 'guard': guard}
    if thresh is not None:
        phase['thresh'] = thresh
    return phase


def entry(plan=None, expect='plan', **kw):
    e = {'index': 1, 'command': 'comando', 'expect': expect, 'why': None}
    if expect == 'plan':
        e['plan'] = plan or []
        e.setdefault('unsupported', [])
    e.update(kw)
    return e


def intent(plan, unsupported=None):
    return {'plan': plan, 'unsupported': [] if unsupported is None else unsupported}


# --------------------------------------------------------------------------
# comparison
# --------------------------------------------------------------------------
def test_manoeuvre_ignores_a_thresh_the_key_omits():
    verdict = sc.grade(intent([S('wall', 3.0)]), None, entry([S('wall')]))
    assert verdict['correct_manoeuvre'] is True
    assert verdict['correct_exact'] is False, 'exact must see the extra thresh'


def test_exact_accepts_the_same_thresh():
    verdict = sc.grade(intent([S('wall', 1.0)]), None, entry([S('wall', 1.0)]))
    assert verdict['verdict'] == 'correct'
    assert verdict['correct_exact'] is True


def test_wrong_guard_fails_both_verdicts():
    verdict = sc.grade(intent([S('wall', 2.0)]), None, entry([S('distance', 2.0)]))
    assert verdict['verdict'] == 'wrong'
    assert verdict['failure'] == 'wrong_plan'
    assert verdict['blame'] == 'model'


def test_an_extra_phase_is_wrong():
    verdict = sc.grade(
        intent([S('wall'), {'mode': 'turn', 'dir': 'left'}, S('wall')]),
        None, entry([S('wall'), {'mode': 'turn', 'dir': 'left'}]))
    assert verdict['verdict'] == 'wrong'


def test_phase_order_matters():
    verdict = sc.grade(
        intent([{'mode': 'turn', 'dir': 'left'}, S('wall')]),
        None, entry([S('wall'), {'mode': 'turn', 'dir': 'left'}]))
    assert verdict['verdict'] == 'wrong'


def test_unparseable_output_is_malformed():
    verdict = sc.grade(None, 'no JSON value', entry([S('wall')]))
    assert verdict['failure'] == 'malformed'
    assert verdict['blame'] == 'model'


# --------------------------------------------------------------------------
# refusals
# --------------------------------------------------------------------------
def test_a_refusal_must_name_something():
    verdict = sc.grade(intent([]), None, entry(expect='refuse'))
    assert verdict['failure'] == 'empty_refusal', 'a silent give-up is not a refusal'


def test_a_named_refusal_is_correct():
    verdict = sc.grade(intent([], ['vai dalla porta']), None, entry(expect='refuse'))
    assert verdict['verdict'] == 'correct'


def test_a_plan_where_a_refusal_was_expected_is_accepted_wrong():
    verdict = sc.grade(intent([S('wall')]), None, entry(expect='refuse'))
    assert verdict['failure'] == 'accepted_wrong'


def test_an_empty_plan_where_a_plan_was_expected_is_refused_wrong():
    verdict = sc.grade(intent([]), None, entry([S('wall')]))
    assert verdict['failure'] == 'refused_wrong'


# --------------------------------------------------------------------------
# blame (rulings R2 and R8)
# --------------------------------------------------------------------------
def test_the_promised_front_object_default_blames_the_system():
    key = entry([S('front_object', 1.0)], thresh_source='default')
    verdict = sc.grade(intent([S('front_object')]), None, key)
    assert verdict['verdict'] == 'wrong'
    assert verdict['blame'] == 'system', 'BUG-02 is a pipeline defect, not a model one'


def test_a_spoken_threshold_the_model_dropped_blames_the_model():
    key = entry([S('front_object', 1.5)], thresh_source='spoken')
    verdict = sc.grade(intent([S('front_object')]), None, key)
    assert verdict['blame'] == 'model'


def test_unjudged_entries_are_not_scored():
    verdict = sc.grade(intent([S('wall')]), None, {'index': 1, 'expect': None})
    assert verdict['verdict'] == 'unjudged'


# --------------------------------------------------------------------------
# end to end
# --------------------------------------------------------------------------
def _capture(tmp_path, sha, command='vai dritto', raw=None):
    cap = tmp_path / 'run'
    cap.mkdir()
    (cap / 'report.json').write_text(json.dumps({'session': {'commands_sha256': sha}}))
    if raw is None:
        raw = json.dumps({'plan': [S('wall')], 'unsupported': []})
    (cap / 'events.jsonl').write_text(json.dumps({
        'input': {'command': command},
        'thought': {'raw_output': raw},
    }) + '\n')
    return cap


def _key(tmp_path, sha, **overrides):
    key = {'commands_sha256': sha, 'rulings': [{'id': 'R1'}],
           'commands': [{'index': 1, 'command': 'vai dritto', 'expect': 'plan',
                         'plan': [S('wall')], 'unsupported': []}]}
    key['commands'][0].update(overrides)
    keydir = tmp_path / 'answer_key'
    keydir.mkdir(exist_ok=True)
    (keydir / f'key_{sha[:12]}.json').write_text(json.dumps(key))
    return keydir / f'key_{sha[:12]}.json'


def test_end_to_end_writes_eval_and_records_the_key_sha(tmp_path):
    sha = 'a' * 64
    cap = _capture(tmp_path, sha)
    _key(tmp_path, sha)

    assert sc.main([str(cap)]) == 0

    ev = json.loads((cap / 'eval.json').read_text())
    assert ev['totals']['judged'] == 1
    assert ev['totals']['correct_manoeuvre'] == 1
    assert ev['session']['key_sha256'], 'the eval must name the key that graded it'
    assert ev['session']['rulings'] == ['R1']
    assert (cap / 'eval.md').is_file()


def test_a_wrong_plan_returns_nonzero(tmp_path):
    sha = 'b' * 64
    cap = _capture(tmp_path, sha)
    _key(tmp_path, sha, plan=[S('distance', 2.0)])
    assert sc.main([str(cap)]) == 1


def test_no_key_for_this_corpus_is_a_skip(tmp_path):
    """An ad-hoc sweep of a different file has no key and must not look broken."""
    cap = _capture(tmp_path, 'c' * 64)
    _key(tmp_path, 'd' * 64)
    assert sc.main([str(cap)]) == 3


def test_refuses_an_explicit_key_for_another_corpus(tmp_path):
    cap = _capture(tmp_path, 'c' * 64)
    foreign = _key(tmp_path, 'd' * 64)
    with pytest.raises(SystemExit):
        sc.main([str(cap), '--key', str(foreign)])


def test_quiet_prints_only_the_summary_line(tmp_path, capsys):
    sha = 'e' * 64
    cap = _capture(tmp_path, sha)
    _key(tmp_path, sha)
    sc.main([str(cap), '--quiet'])
    out = capsys.readouterr().out.strip().splitlines()
    assert len(out) == 1 and out[0].startswith('judged')
