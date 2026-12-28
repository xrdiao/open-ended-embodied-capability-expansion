from local_device import *
import qualification,collections,ast
assert qualification.verify()==read(R/'private/qualified.json')
assert not list(P('runner/channels').iterdir()) and not list(P('runner/dispatch').glob('*.start.json'))
assert 'TESTS PASSED' in P('test/smoke.log').read_text()
assert len(list(P('test').glob('*/*/accept.json')))==22
for file in P('test').glob('*/*/accept.json'):
 x=read(file);assert x['success'] and x['identical'] and x['opened'] and x['replay_max_error']==0
for mode in ('online','offline'):
 p=read(P('runner/dispatch/ready-'+mode+'.json'));assert p['verified']
cfg=read(P('SEATS.json'));assert len(cfg['order'])==len(set(cfg['order']))==24
cells=collections.Counter()
for s,x in cfg['seats'].items():
 d=P('seats')/s
 assert x['brief']==digest(d/'TASK.txt')
 assert not (d/'run.py').exists()
 assert x['seconds']==3600 and x['practice']==30
 assert x['online']==(x['group']!='offline')
 cells[(x['group'],x['task'])]+=1
assert len(cells)==8 and set(cells.values())=={3}
for p in [*P('.').glob('*.py'),*P('runner').glob('*.py')]:ast.parse(p.read_text())
files=[*P('.').glob('*.py'),*P('runner').glob('*.py'),*P('seats').glob('*/*'),*P('test').glob('*/*/accept.json'),P('runner/local.json'),P('start_batch.sh'),P('SEATS.json'),P('PREREG.md'),P('test/smoke.log'),P('test/bridge.log'),R/'private/qualified.json',R/'tools/search_audit.py',*list((R/'runner').glob('*.py'))]
def seal(path,li,base):
 with path.open('x') as out:
  for p in sorted(li):out.write(digest(p)+'  '+os.path.relpath(p,base)+'\n')
seal(P('RELEASE.sha256'),files,BASE)
seal(P('runner/manifest.sha256'),[P('RELEASE.sha256'),P('SEATS.json')],BASE/'runner')
print('SEALED',cells)

