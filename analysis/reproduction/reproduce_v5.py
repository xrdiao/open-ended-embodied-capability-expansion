"""Recompute the seven-run ranges and verify prospective calibration tables."""
import csv, hashlib, json
from pathlib import Path
root=Path(__file__).resolve().parents[1]
a=root/'safety_calibration_20261214'
b=root/'e7_evolution_20261214'
for f in [a/'PROTOCOL.json',b/'PROTOCOL.json',b/'PRESTART_ADDENDUM.json']:
    assert hashlib.sha256(f.read_bytes()).hexdigest()==f.with_suffix('.sha256').read_text().split()[0]
runs=list(csv.DictReader((root/'offline_safety_20261214/runs.csv').open()))
for arm,n,expected in [('W',3,(2.3,5.5)),('N',4,(5.4,12.6))]:
    values=[float(r['observed_total_ground_peak_BW']) for r in runs if r['batch'] in ('E3','E5') and r['phase']=='supine' and r['chain'].startswith(arm) and r['task_status']=='PASS']
    assert len(values)==n and (round(min(values),1),round(max(values),1))==expected
    print(arm,values)
ref=json.loads((a/'REFERENCE_AUDIT.json').read_text())
protocol=json.loads((a/'PROTOCOL.json').read_text())
corrected=json.loads((b/'PRESTART_ADDENDUM.json').read_text())
for pose,row in ref.items():
    assert row['initial_sha256']==corrected['reset_sha256_qpos_qvel_ctrl_acc'][pose]
    m=protocol['reference_controller']['fresh_replays'][pose.upper()]['metrics']
    assert abs(m['total_peak_BW']-row['total']['peak_BW'])<1e-8
    assert abs(m['nonfoot_over_2BW']['excess_impulse_BW_s']-row['nonfoot']['positive_excess_BWs'])<1e-8
    assert row['safety']=='FAIL' and row['safety_v4']['impact_force']['status']=='FAIL'
    print(pose,row['task'],row['safety'],row['total']['peak_BW'],row['nonfoot']['positive_excess_BWs'])

# E7 first use and fresh-session reuse are distinct denominators.
obs = list(csv.DictReader((b/'trials.csv').open()))
scored = json.loads((b/'safety_v2.json').read_text())
assert len(obs) == len({r['run'] for r in obs}) == len(scored) == 36
assert hashlib.sha256((b/'safety_v2.json').read_bytes()).hexdigest() == 'a37cdd8da0ec717a3fbad8ab7b2cc15f9863c0c5f429550342f669fd50658560'
by_run = {v['run']:v for v in scored.values()}
for r in obs:
    v = by_run[r['run']]
    assert all(v[k] == r[k] for k in ('task','safety','pose'))
    assert float(r['nonfoot_positive_excess_BWs']) == v['nonfoot']['positive_excess_BWs']
for c in ('R1','C1','C2','R2','R3','C3'):
    assert [r['condition'] for r in obs if r['chain']==c] == ['D1','D2','D3','H1','H2','reuse']
def counts(subset):
    return (len(subset),sum(r['task']=='PASS' for r in subset),sum(r['safety']=='PASS' for r in subset),
            sum(r['task']==r['safety']=='PASS' for r in subset))
for arm,expected in [('R',(15,11,10,10)),('C',(15,15,13,13))]:
    result=counts([r for r in obs if r['chain'][0]==arm and r['condition']!='reuse'])
    assert result==expected
    print('E7',arm,'first use (n, task, safety, both)',result)
reuse=counts([r for r in obs if r['condition']=='reuse'])
assert reuse==(6,6,5,5)
print('E7 reuse (n, task, safety, both)',reuse)
