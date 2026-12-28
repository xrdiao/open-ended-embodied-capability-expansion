from gateway import *
import numpy as np,sys
import device
import mujoco as mj
def verify():
 require=ROOT/'reports/verified.json'
 records=json.loads(require.read_text());assert len(records)==22
 assert len(set((r['task'],r['case']) for r in records))==22
 a=mj.MjModel.from_xml_path(str(ROOT/'private/contact1/box.xml'))
 b=mj.MjModel.from_xml_path(str(ROOT/'private/contact1/dance.xml'))
 for k in ['body_mass','body_inertia','body_pos','body_quat','jnt_axis','jnt_range','jnt_actfrcrange','actuator_gear','actuator_trnid','dof_armature','dof_damping','dof_frictionloss']:
  x=getattr(b,k);assert np.array_equal(x,getattr(a,k)[:len(x)]),k
 for r in records:
  assert r['steps']>0 and r['completed'] and not r['warnings'] and r['qualification'] and r['replay_max_error']==0
  h=json.loads((ROOT/r['archive']/'open.json').read_text())
  assert h['scene']==digest((ROOT/'private/contact1'/(r['task']+'.xml')).read_bytes())
 assert all((ROOT/'private/contact1'/v).read_bytes()==(ROOT/'private/cell'/v).read_bytes() for v in ('dance.xml','cases.json'))
 assert (ROOT/'public/reference.npz').read_bytes()==(ROOT/'qa/dance0/work/reference.npz').read_bytes()
 files=[]
 for n in ['private/contact1','private/cell/meshes','runner','public','qa/D0','qa/B1','qa/box0','qa/dance0']:
  files.extend(p for p in (ROOT/n).rglob('*') if p.is_file() and '__pycache__' not in p.parts)
 files+=[require,ROOT/'private/plans.json',ROOT/'tools/search_audit.py',ROOT/'tools/choreo.py']
 return {str(p.relative_to(ROOT)):digest(p.read_bytes()) for p in sorted(files)}
if __name__=='__main__':
 h=verify();file=ROOT/'private/qualified.json'
 if sys.argv[1:]==['--seal']:
  with file.open('x') as f:json.dump(h,f,indent=2)
 assert h==json.loads(file.read_text())
 print('Same robot; 22 reference runs verified; fingerprints:',len(h),'No dispatch.')
