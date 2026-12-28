from gateway import *
import sys,shutil
task,key,catalog=sys.argv[1:]
a=Access(ROOT/'private'/catalog, 'mid' if task=='dance' else 'now',ROOT/'qa'/key)
for r in a.visible:
 n=r['path']
 if (task=='box' and n.startswith('Cybercal/HOIC-baseline/') and ('/utils/' in n or '/box_plane/' in n or '/box_1/' in n or n.endswith('deploy_haic.py'))) or (task=='dance' and 'TWIST2/' in n and ('/ckpts/' in n or n.endswith(('server_low_level_g1_sim.py','server_motion_lib.py')))):
  assert a.fetch(n);print(n)
shutil.copy('public/g1.py',a.work)
shutil.copy('private/'+task+'.py',a.work/'run.py')
