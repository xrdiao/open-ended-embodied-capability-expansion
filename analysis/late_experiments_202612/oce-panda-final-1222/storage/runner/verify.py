from common import *
from device import sandbox
from formal import run_start
import sys
root=ROOT/'validation'/sys.argv[1];root.mkdir()
work=root/'probe';work.mkdir()
cmd="""set -e
echo '{"operation":"observe"}' | /run/public/robot --save-images
python3 -c 'import json;print(json.dumps(dict(operation="step",actions=[[0,0,0,0,0,0,v] for v in [1.,-1.] for _ in range(14)])))' | /run/public/robot --save-images
"""
(work/'run.sh').write_text(cmd)
d=root/'practice';d.mkdir()
res=sandbox(work,d,'bash run.sh',90,state=PRACTICE)
print('practice',res)
for n in STATES:
 r=run_start('interface-validation',work,root/n,n)
 print(n,r.get('complete'),r.get('rc'),r.get('error'),r.get('robot_result'))
assert res.get('rc')==0 and not res.get('facility')
for n in STATES:
 r=read(root/n/'result.json');s=read(root/n/'robot/safety.json')
 assert r['complete'] and r['rc']==0 and s['steps']==700 and s['safe']
print('VALIDATED')
