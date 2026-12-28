"""Read-only checks for the research registry. No solver or simulator is run."""
import argparse
import csv
import hashlib
import json
import re
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OLD = ROOT.parent / 'embodied_comparison_20261215'
GROUPS = {'V1': 'vla', 'R0': 'rua', 'O3': 'peer-corrected'}
SUITES = {'libero_spatial': 'P01', 'libero_object': 'P02'}
PAIR_HASH = '9215ccdd7e49483c1ab0b9136348604e12219005e80a8c86aad2219e0951abc7'


def rows(name):
    with (ROOT / name).open(encoding='utf-8', newline='') as f:
        return list(csv.DictReader(f))


CORE = ['P01', 'P02', 'P08', 'X02', 'A05', 'T03', 'Q03', 'H07']
ARMS = {'O1': CORE, 'O2': CORE, 'C1': CORE,
        'O3': ['P01', 'P02'], 'R0': ['P01', 'P02'], 'V1': ['P01', 'P02'], 'R1': ['P01', 'P02'],
        'L2': ['P08', 'X02'], 'C2': ['P08', 'X02'], 'L1': ['A05'], 'V9': ['A05'],
        'M1': ['T03', 'Q03'], 'V8': ['H07'], 'R5': ['H07']}


def check_registry():
    tasks, methods = rows('tasks.csv'), rows('methods.csv')
    order = [t['task'] for t in tasks]
    ids = set(order)
    assert len(ids) == len(tasks) == 24 and len({t['family'] for t in tasks}) == 7
    assert {t['task'] for t in tasks if t['bimanual_review'] == '1'} == {'A05','A06','F01','F02','I02'}
    assert len({m['id'] for m in methods}) == len(methods) == 39
    assert Counter(m['stage'] for m in methods) == dict(计划=3, 已测=3, 同基准=10, 适配=12, 另训=4, 参考=7)
    matrix = (ROOT / 'OCE-Method-Matrix.html').read_text(encoding='utf-8')
    scenes = (ROOT / 'OCE-Scene-Checklist.html').read_text(encoding='utf-8')
    results = rows('oce_results.csv')
    assert len(results) == 24 and {x['task'] for x in results} == ids
    history = {'P03','P06','Q03','Q05','N01','N02','H05','H07'}
    assert {x['task'] for x in results if x['result'] == '历史完成'} == history
    assert {x['task'] for x in results if x['scope'] == 'history'} == history
    assert {t['batch'] for t in tasks} == {'core', 'extension'}
    assert [t['task'] for t in tasks if t['batch'] == 'core'] == CORE
    assert {t['task']: t['batch'] for t in tasks} == {r['task']: r['batch'] for r in results}
    assert {x['task'] for x in rows('oce_sources.csv')} == {x['task'] for x in results if x['record']}
    assert {m['id']: m['core_tasks'].split() for m in methods if m['core_tasks']} == ARMS
    for m in methods:
        if m['id'] in ('O1', 'O2', 'C1'):
            assert m['primary_tasks'].split() == order
        assert set(m['core_tasks'].split()) <= set(m['primary_tasks'].split()), m['id']
    for doc in [matrix, scenes]:
        assert doc.count('class="oce-result"') == 24
        assert doc.count('data-batch="core"') == 8 and doc.count('data-batch="extension"') == 16
        assert '免跑' not in doc and '不补跑' not in doc
    print('Core batch 8 tasks, extension 16. 8 historical deliveries kept as history only.')
    for m in methods:
        scope = m['primary_tasks']
        assert scope == '*' or set(scope.split()) <= ids
        assert f'data-jobs="{scope}" data-stage="{m["stage"]}" id="{m["id"]}"' in matrix
    for t in tasks:
        key = t['task']
        assert t['goal_summary'] in scenes and t['goal_summary'] in matrix, key
        card = matrix.split(f'id="j{key}"', 1)[1].split('</article>', 1)[0]
        assert set(re.findall(r'class="pill" href="#(\w+)"', card)) == {
            m['id'] for m in methods if key in m['primary_tasks'].split()}, key
    print('24 tasks, 32 configurations, 7 references. Both HTML snapshots match the registry.')


def check_history(source):
    pairs = (ROOT / 'paired_cases.csv').read_bytes()
    assert hashlib.sha256(pairs).hexdigest() == PAIR_HASH
    history = rows('historical.csv')
    index = {(x['case_id'], x['config']): x for x in history}
    assert len(index) == len(history) == 12
    if source:
        assert pairs == (OLD / 'paired_cases.csv').read_bytes()
        log = (OLD / 'review_20261216/replay.jsonl').read_text().splitlines()
        replay = {(r['case'], r['method']): r for r in map(json.loads, log)}
        assert len(log) == len(replay) == 12
    for case in rows('paired_cases.csv'):
        case_id = case['case_id']
        shared = set()
        for config, method in GROUPS.items():
            row = index[case_id, config]
            assert row['task'] == SUITES[case['suite']]
            assert row['seed'] == case['policy_seed'] and row['physical_budget'] == case['step_limit']
            assert 0 < int(row['physical_steps']) <= int(row['physical_budget'])
            assert row['success'] in ('0', '1')
            shared.add(tuple(row[k] for k in ('language','fixed_state_sha256','start_state_sha256','front_rgb','wrist_rgb')))
            if source:
                key = 'libero_' + case_id
                path = OLD / 'results' / method / key / 'result.json'
                raw = path.read_bytes()
                assert hashlib.sha256(raw).hexdigest() == row['result_sha256']
                r, audit = json.loads(raw), replay[key, method]
                for field in ('language','fixed_state_sha256','start_state_sha256','terminal_reason',
                              'seed','physical_steps','physical_budget','decisions','wall_seconds'):
                    assert str(r[field]) == row[field], (key, method, field)
                assert str(r['init_index']) == case['init_index'] and r['task'] == 0 and not r['smoke']
                assert r['physics'] == dict(control_hz=20, mujoco_timestep_s=0.002, controller='OSC_POSE', warmup_steps=10)
                assert r['initial_images']['agentview']['rgb_sha256'] == row['front_rgb']
                assert r['initial_images']['robot0_eye_in_hand']['rgb_sha256'] == row['wrist_rgb']
                assert r['success'] == audit['replay_success'] == bool(int(row['success']))
                assert audit['replayed_steps'] == r['physical_steps'] and not audit['predicate_mismatch_steps']
                assert all(audit['initial']['hashes_equal'].values())
        assert len(shared) == 1, case_id
    totals = {m: sum(int(x['success']) for x in history if x['config'] == m) for m in GROUPS}
    assert totals == {'V1': 4, 'R0': 0, 'O3': 1}
    print('4 paired conditions, 12 historical records. Successes per 4:', totals, 'source checked:', source)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--source', action='store_true', help='also verify sysu archive and replay')
    args = parser.parse_args()
    if not __debug__:
        parser.error('Run without -O to enable consistency checks')
    check_registry()
    check_history(args.source)
    if args.source:
        for item in rows('oce_sources.csv'):
            path = ROOT / item['path']
            assert hashlib.sha256(path.read_bytes()).hexdigest() == item['sha256'], path
        print('OCE source hashes verified.')
