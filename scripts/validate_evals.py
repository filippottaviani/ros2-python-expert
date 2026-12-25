"""Validate eval schemas, trigger cases, SKILL.md links, and SKILL.md length."""
import json
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
MAX_SKILL_LINES = 50


def validate_evals(path: pathlib.Path) -> int:
    """Validate evals.json schema and return the number of eval cases."""
    data = json.loads(path.read_text(encoding='utf-8'))
    assert data.get('skill_name') == 'ros2-python-expert', 'unexpected skill_name'
    evals = data.get('evals')
    assert isinstance(evals, list) and evals, 'evals must be a non-empty list'
    seen_ids: set[int] = set()
    seen_names: set[str] = set()
    for entry in evals:
        eval_id = entry.get('id')
        name = entry.get('name')
        assert isinstance(eval_id, int) and eval_id not in seen_ids, f'invalid id: {eval_id}'
        assert isinstance(name, str) and name and name not in seen_names, f'invalid name: {name}'
        assert isinstance(entry.get('prompt'), str) and entry['prompt'].strip(), 'missing prompt'
        assert isinstance(entry.get('expected_output'), str) and entry['expected_output'].strip()
        assertions = entry.get('assertions')
        assert isinstance(assertions, list) and assertions, f'{name}: assertions must be non-empty'
        assert all(isinstance(a, str) and a.strip() for a in assertions), f'{name}: bad assertion'
        seen_ids.add(eval_id)
        seen_names.add(name)
    return len(evals)


def validate_triggers(path: pathlib.Path) -> tuple[int, int]:
    """Validate trigger_cases.json and return (positive, negative) counts."""
    cases = json.loads(path.read_text(encoding='utf-8'))
    assert isinstance(cases, list) and cases, 'trigger cases must be a non-empty list'
    positives = 0
    negatives = 0
    for case in cases:
        assert isinstance(case.get('query'), str) and case['query'].strip(), 'missing query'
        should_trigger = case.get('should_trigger')
        assert isinstance(should_trigger, bool), 'should_trigger must be bool'
        if should_trigger:
            positives += 1
        else:
            negatives += 1
    assert positives > 0 and negatives > 0, 'need both positive and negative trigger cases'
    return positives, negatives


def validate_skill(path: pathlib.Path) -> tuple[int, int]:
    """Verify SKILL.md line budget and all referenced templates/references paths."""
    text = path.read_text(encoding='utf-8')
    line_count = len(text.splitlines())
    assert line_count <= MAX_SKILL_LINES, (
        f'SKILL.md has {line_count} lines (limit: {MAX_SKILL_LINES})'
    )
    refs = re.findall(r'(?:templates|references)/[\w./-]+', text)
    for ref in refs:
        assert (ROOT / ref).exists(), f'missing path referenced in SKILL.md: {ref}'
    return line_count, len(refs)


def main() -> int:
    """Run all metadata checks and print a compact summary."""
    eval_count = validate_evals(ROOT / 'evals' / 'evals.json')
    pos, neg = validate_triggers(ROOT / 'evals' / 'trigger_cases.json')
    lines, refs = validate_skill(ROOT / 'SKILL.md')
    print(f'evals: OK ({eval_count} cases)')
    print(f'triggers: OK ({pos} positive, {neg} negative)')
    print(f'SKILL.md: OK ({lines}/{MAX_SKILL_LINES} lines, {refs} valid refs)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
