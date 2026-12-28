#!/usr/bin/env python3
"""Build derived, auditable G1 result tables without touching raw/frozen records."""

import csv
import hashlib
import json
from pathlib import Path

REPO = Path('/home/sysu/atest/franka_agent_trial')
G1 = REPO / 'analysis' / 'g1_pilot_20261217'
REC = G1 / 'recovery-v1'
RAW = Path('/home/sysu/atest/oce-g1-pilot-20261217')


def load(path):
    with open(path, encoding='utf-8') as f:
        return json.load(f)


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def rel(path):
    path = Path(path).resolve()
    try:
        return str(path.relative_to(REPO))
    except ValueError:
        return str(path)


def write_csv(path, columns, rows):
    with open(path, 'w', encoding='utf-8', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=columns, lineterminator='\r\n')
        writer.writeheader()
        writer.writerows(rows)


def evaluation_dirs(seat):
    if seat == 'a0-1':
        return {'S': RAW / 'eval' / 'a0-1' / '0', 'H': RAW / 'eval' / 'a0-1' / '1'}, RAW / 'eval' / 'a0-1'
    base = RAW / 'recovery-v1' / 'eval' / seat
    if seat in ('a1-1-r1', 'a2-1'):
        base = base / 'compat-py310'
    return {'S': base / 'S-1', 'H': base / 'H-1'}, base


acceptance = load(REC / 'ACCEPTANCE.json')
review = load(REC / 'REPORT_REVIEW.json')
by_seat = {entry['seat']: entry for entry in acceptance}
order = ['a0-1', 'a0-2', 'a0-3', 'a1-1-r1', 'a1-2', 'a1-3', 'a2-1', 'a2-2', 'a2-3']

start_columns = [
    'target_seat', 'attempt', 'condition', 'start', 'strict', 'task_status',
    'standing_span_s', 'success_at_s', 'max_height_m', 'end_height_m',
    'end_torso_deg', 'post_exit_stance', 'post_exit_span_s', 'rc',
    'safety_status', 'peak_nonfoot_ground_N', 'peak_foot_ground_N',
    'accepted_low', 'command_rejects', 'first_control_s', 'sim_time_s',
    'exit_sim_time', 'candidate_sha256', 'candidate_ref', 'report_verdict',
    'eval_result_path', 'eval_result_sha256',
]

start_rows = []
verified_results = 0
for seat in order:
    entry = by_seat[seat]
    dirs, base = evaluation_dirs(seat)
    candidate = load(base / 'candidate.json') if (base / 'candidate.json').exists() else {}
    if seat == 'a0-1':
        candidate_ref = rel(RAW / 'frozen-a0-1')
        verdict = 'consistent'
    else:
        candidate_ref = rel(RAW / 'recovery-v1' / ('frozen-' + seat))
        verdict = entry.get('report_verdict') or review.get(seat, {}).get('verdict', '')
    for start in ('S', 'H'):
        tech = entry['technical'][start]
        result_path = dirs[start] / 'result.json'
        result = load(result_path)
        if result != tech:
            keys = sorted(set(result) | set(tech))
            diffs = [k for k in keys if result.get(k) != tech.get(k)]
            raise SystemExit('mismatch %s %s: %s' % (seat, start, diffs))
        verified_results += 1
        row = {
            'target_seat': entry.get('target', seat),
            'attempt': seat,
            'condition': entry['condition'],
            'start': start,
            'strict': 'pass' if result.get('task_status') == 'PASS' and result.get('rc') == 0 else 'fail',
        }
        for key in start_columns:
            if key not in row:
                row[key] = ''
        for key in (start_columns):
            if key in ('post_exit_stance', 'post_exit_span_s'):
                row[key] = result.get('post_exit_stance') if key == 'post_exit_stance' else result.get('span_s')
            elif key in result:
                row[key] = result[key]
        row['candidate_sha256'] = candidate.get('sha256', '')
        row['report_verdict'] = verdict
        row['eval_result_path'] = rel(result_path)
        row['eval_result_sha256'] = sha256(result_path)
        start_rows.append(row)

write_csv(G1 / 'FINAL_START_RESULTS.csv', start_columns, start_rows)

attempt_columns = [
    'target_seat', 'attempt', 'condition', 'attempt_status', 'starts_evaluated',
    'strict_pass_starts', 'delivered', 'standing_span_S_s', 'standing_span_H_s',
    'post_exit_span_S_s', 'post_exit_span_H_s', 'rc_S', 'rc_H', 'safety_status',
    'candidate_sha256', 'report_verdict', 'solver_started', 'frozen_at',
    'native_calls', 'device_requests', 'practice_disruptions', 'eval_dir',
    'native_thread', 'native_turn', 'native_archive_sha256', 'note',
]

attempt_rows = []
for seat in order:
    entry = by_seat[seat]
    dirs, base = evaluation_dirs(seat)
    candidate = load(base / 'candidate.json') if (base / 'candidate.json').exists() else {}
    s = entry['technical']['S']
    h = entry['technical']['H']
    pass_starts = sum(1 for t in (s, h) if t.get('task_status') == 'PASS' and t.get('rc') == 0)
    verdict = entry.get('report_verdict') or review.get(seat, {}).get('verdict', '')
    native = entry.get('native', {})
    terminal = native.get('terminal', {})
    device = entry.get('device', {})
    note = ''
    if seat == 'a0-1':
        raw_native = load(RAW / 'native' / 'a0-1.json')
        started = raw_native.get('started')
        frozen_at = raw_native.get('freeze', {}).get('frozen_at')
        calls = raw_native.get('terminal', {}).get('calls')
        thread = raw_native.get('terminal', {}).get('thread')
        turn = raw_native.get('terminal', {}).get('turn')
        archive_sha = raw_native.get('paths', {}).get('sha256')
        verdict = 'consistent'
        note = 'v1 原始有效席；恢复验收沿用，未重测'
    else:
        started = (native.get('turns') or [{}])[0].get('at')
        frozen_at = entry.get('freeze', {}).get('frozen_at')
        calls = terminal.get('calls')
        thread = terminal.get('thread')
        turn = terminal.get('turn')
        archive_sha = native.get('sha256')
    if seat == 'a1-1-r1':
        note = '双起点未达站立判据；S/H 最大骨盆高度约 0.43/0.41 m，站立 0 s；方法失败'
    attempt_rows.append({
        'target_seat': entry.get('target', seat),
        'attempt': seat,
        'condition': entry['condition'],
        'attempt_status': 'valid_formal',
        'starts_evaluated': 2,
        'strict_pass_starts': pass_starts,
        'delivered': 'yes' if pass_starts == 2 else 'no',
        'standing_span_S_s': s.get('standing_span_s'),
        'standing_span_H_s': h.get('standing_span_s'),
        'post_exit_span_S_s': s.get('span_s'),
        'post_exit_span_H_s': h.get('span_s'),
        'rc_S': s.get('rc'),
        'rc_H': h.get('rc'),
        'safety_status': s.get('safety_status'),
        'candidate_sha256': candidate.get('sha256', ''),
        'report_verdict': verdict,
        'solver_started': started,
        'frozen_at': frozen_at,
        'native_calls': calls,
        'device_requests': len(device.get('requests', [])) if device else '',
        'practice_disruptions': len(device.get('disruptions', [])) if device else '',
        'eval_dir': rel(base),
        'native_thread': thread,
        'native_turn': turn,
        'native_archive_sha256': archive_sha,
        'note': note,
    })

# Preserve the original A1-1 facility-missing attempt separately.
facility_note = 'G1 服务在练习中记录 DDS 无效类型消息后 SIGSEGV(-11)，未产生 lowstate 与正式 S/H 轨迹；原设施缺测保留，不计入有效分母'
facility_native = {}
if (RAW / 'native' / 'a1-1.json').exists():
    raw_facility = load(RAW / 'native' / 'a1-1.json')
    facility_native = raw_facility.get('terminal', {})
attempt_rows.insert(3, {
    'target_seat': 'a1-1',
    'attempt': 'a1-1',
    'condition': 'A1',
    'attempt_status': 'facility_missing',
    'starts_evaluated': 0,
    'strict_pass_starts': '',
    'delivered': 'n/a',
    'standing_span_S_s': '',
    'standing_span_H_s': '',
    'post_exit_span_S_s': '',
    'post_exit_span_H_s': '',
    'rc_S': '',
    'rc_H': '',
    'safety_status': '',
    'candidate_sha256': '',
    'report_verdict': '',
    'solver_started': '',
    'frozen_at': '',
    'native_calls': facility_native.get('calls', ''),
    'device_requests': '',
    'practice_disruptions': '',
    'eval_dir': '',
    'native_thread': facility_native.get('thread', ''),
    'native_turn': facility_native.get('turn', ''),
    'native_archive_sha256': '',
    'note': facility_note,
})

write_csv(G1 / 'FINAL_ATTEMPT_RESULTS.csv', attempt_columns, attempt_rows)

conditions = {}
for cond in ('A0', 'A1', 'A2'):
    cond_attempts = [r for r in attempt_rows if r['condition'] == cond]
    cond_valid = [r for r in cond_attempts if r['attempt_status'] == 'valid_formal']
    conditions[cond] = {
        'target_seats': 3,
        'attempts': len(cond_attempts),
        'valid_formal': len(cond_valid),
        'passed_both_starts': sum(1 for r in cond_valid if r['delivered'] == 'yes'),
        'failed_method': sum(1 for r in cond_valid if r['delivered'] == 'no'),
        'facility_missing': sum(1 for r in cond_attempts if r['attempt_status'] == 'facility_missing'),
    }

valid_attempts = [r for r in attempt_rows if r['attempt_status'] == 'valid_formal']
summary = {
    'scope': 'G1 minimal three-condition ablation; one task, two frozen starts, three target seats per condition',
    'counts': {
        'target_seats': 9,
        'attempts': len(attempt_rows),
        'valid_formal': len(valid_attempts),
        'facility_missing': sum(1 for r in attempt_rows if r['attempt_status'] == 'facility_missing'),
        'passed_both_starts': sum(1 for r in valid_attempts if r['delivered'] == 'yes'),
        'failed_both_starts': sum(1 for r in valid_attempts if r['delivered'] == 'no'),
        'valid_starts': len(start_rows),
        'passed_starts': sum(1 for r in start_rows if r['strict'] == 'pass'),
        'failed_starts': sum(1 for r in start_rows if r['strict'] == 'fail'),
    },
    'conditions': conditions,
    'safety_statuses': sorted({r['safety_status'] for r in start_rows}),
    'checks': {
        'acceptance_sha256': sha256(REC / 'ACCEPTANCE.json'),
        'raw_result_files_compared': verified_results,
        'raw_results_match_acceptance': True,
        'report_verdicts': sorted({r['report_verdict'] for r in attempt_rows if r['attempt_status'] == 'valid_formal'}),
    },
    'notes': [
        'Original a1-1 facility missing is preserved separately and is not in the valid denominator.',
        'a1-1-r1 is the A1 target-seat replacement and is counted as a method failure.',
        'A0-1 is the original v1 pass and was not retested.',
        'All safety_status values are NOT_FULLY_EVALUATED.',
    ],
}
with open(G1 / 'FINAL_SUMMARY.json', 'w', encoding='utf-8') as f:
    json.dump(summary, f, ensure_ascii=False, indent=2)
    f.write('\n')

print(json.dumps(summary, ensure_ascii=False, indent=2))
