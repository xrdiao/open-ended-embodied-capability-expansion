from host import *
import host
def generic(ws,command,domain,ready,formal):
 assert not ready
 a=base_command(E,private_network=False)
 i=a.index(str(E));a[i:i+2]=[str(R/'ubuntu-tools'),'/opt/python']
 for q in ('/etc/resolv.conf','/etc/ssl/certs','/etc/ca-certificates','/etc/gai.conf'):
  if Path(q).exists():a+=['--ro-bind',q,q]
 a+=['--unsetenv','CONDA_PREFIX','--bind',str(ws),'/work','--chdir','/work']
 env=dict(HOME='/work',PATH='/opt/python/bin:/usr/bin:/bin',PYTHONPATH='/opt/python/site',ROBOT_INTERFACE='lo',ROBOT_DOMAIN='183',PIP_DISABLE_PIP_VERSION_CHECK='1')
 for k,v in env.items():a+=['--setenv',k,v]
 return a+['--','/bin/bash','-c',command]

