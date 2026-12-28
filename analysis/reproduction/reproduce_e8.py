"""Recompute the E8 tables from closed measurements, no simulator or agent."""
from pathlib import Path
from statistics import mean
import csv,json,hashlib
d=Path(__file__).resolve().parents[1]/'e8_accumulation_20261214'
def load(name):
    with (d/(name+'.csv')).open() as f:return list(csv.DictReader(f))
for row in (d/'PROTOCOL.sha256').read_text().splitlines():
    expected,file=row.split()
    assert hashlib.sha256((d/file).read_bytes()).hexdigest()==expected
tasks=load('tasks')
obs=load('observations')
links=load('lineage')
assert len(tasks)==32 and len({z['run'] for z in obs})==len(obs)==96
assert [z['code'] for z in tasks]==json.loads((d/'PROTOCOL.json').read_text())['order']
assert len({(z['code'],z['unit']) for z in links})==len(links)
for t in tasks:
    c=t['code']
    f,g,r=[v for v in obs if v['code']==c]
    assert [f['case'],g['case']]==(list('12') if c[1]=='A' else list('21'))
    assert all(z['task']==t['H'+z['case']] for z in [f,g])
    first=next((z for z in [f,g] if z['task']=='PASS'),None)
    assert (first or f)['case']==r['case']==t['retest_case'] and r['task']==t['retest']
    assert (first['success_wall_s'] if first else '')==t['first_s']==t['adjusted_s']
    assert float(t['capped_s'])==(float(t['freeze_s']) if first else 1200)
    assert int(t['practice'])<=4
for v in obs:
    n=lambda k:float(v[k])
    fall=n('tilt_deg')>45 if v['code'][-1] in '1268' else n('fall_longest_s')>=.1
    bad=(n('joint_deg')>5 or n('joint_longest_s')>=.1 or n('depth_mm')>20 or n('depth_longest_s')>=.04
         or n('total_peak')>8 or n('total_longest')>=.02 or n('nonfoot_peak')>5 or n('nonfoot_longest')>=.05
         or n('nonfoot_excess')>.1 or fall)
    assert bad==(v['safety']=='FAIL')
def subset(rows,a):return [r for r in rows if r['code'].startswith(a)]
def stats(q):
    return [sum(bool(t['first_s']) for t in q),sum(int(t['practice']) for t in q)]+[round(mean(float(t[k]) for t in q if t[k]),3) for k in ('freeze_s','first_s','capped_s')]
for a in ['OA','NA','OB','NB','O','N']:
    q=subset(tasks,a)
    print(a,'success, practice, prep, conditional first, capped',stats(q))
    for segment in ['123','678']:
        print(segment,stats([t for t in q if t['code'][-1] in segment]))
    print('Both, H1, H2, retained',sum(t['H1']==t['H2']=='PASS' for t in q),sum(t['H1']=='PASS' for t in q),sum(t['H2']=='PASS' for t in q),sum(t['change']=='retained' for t in q))
    for phase in ['formal','retest']:
        g=[z for z in subset(obs,a) if z['phase']==phase]
        print(phase,'task, safety, joint passes',sum(z['task']=='PASS' for z in g),sum(z['safety']=='PASS' for z in g),sum(z['task']==z['safety']=='PASS' for z in g))
        print('maxima',*[max(float(z[k]) for z in g) for k in ('joint_deg','depth_mm','total_peak','total_longest','nonfoot_peak','nonfoot_longest','nonfoot_excess')])
    l=[v for v in subset(links,a) if v['mode']!='unknown']
    assert all(v['source'][:2]==v['code'][:2] and v['source']<v['code'] and v['cases']=='12' for v in l)
    print('links, execution witnesses, unchanged files, unchanged parsed in edited files, adapted, cross-body',len(l),sum(len(v['cases']) for v in l),*[sum(v['mode']==m for v in l) for m in ('same file','same body','adapted')],sum(int(v['cross']) for v in l))
    if len(a)==2:
        print('Validated goals',len({family for t,family in zip(q,['follow','follow','rise','rise','approach','approach','rise-press','follow']) if t['first_s']}))
for ab in 'AB':
    o,n=[subset(tasks,arm+ab) for arm in 'ON']
    diff=[float(u['capped_s'])-float(v['capped_s']) for u,v in zip(o,n)]
    print(ab,'cost gaps',diff,'change in gap',mean(diff[-3:])-mean(diff[:3]))
