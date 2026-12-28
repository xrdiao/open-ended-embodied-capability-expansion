"""Read the exported study record with Python 3 standard library only."""
import json,hashlib
from pathlib import Path
root=Path(__file__).resolve().parent
read=lambda p:json.loads((root/p).read_text())
data=read('series.json')
results=read('contrasts.json')
assert sorted(data)==['a0','a1','b0','b1']
for k,r in data.items():
 t,i=k
 for file in (root/t).iterdir():
  if file.name in read(t+'/manifest.json'):
   assert hashlib.sha256(file.read_bytes()).hexdigest()==read(t+'/manifest.json')[file.name]
 for arm in ['formal','full','zero']:
  j=read(t+'/'+i+'.result.json') if arm=='formal' else results[k][arm]['result']
  row=r[arm];mask=row['stance'];ex=row['exit']
  assert len(mask)==len(row['height_mm'])==row['count']
  assert abs((max(map(len,mask.split('0')))-1)*.002-j['standing_span_s'])<1e-7 or ('1' not in mask and j['standing_span_s']==0)
  assert ex==j['exit_index'] and len(mask)-ex>=1501
  assert (mask[ex:ex+1501]=='1'*1501)==j['post_exit_stance']
  assert j['sustained']==(arm!='zero')
  if arm!='zero':assert '0' not in mask[ex:]
 ix=r['switch_index']
 assert r['observed_suffix_digest']==r['switch']['digest']
 assert r['switch']['stance']==r['full']['stance'][ix:]
 assert r['switch']['height_mm']==r['full']['height_mm'][ix:]
 assert r['switch']['count']==r['release']['count']
 assert r['release']['stance'][r['full']['exit']-ix]=='0'
 print(k,'matched switch, full hold, zero and release failures')
