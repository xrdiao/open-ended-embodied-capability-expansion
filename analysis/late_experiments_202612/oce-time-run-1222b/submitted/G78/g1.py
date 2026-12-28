import numpy as np,sys
def states():
 while True:
  b=sys.stdin.buffer.read(688)
  if not b:return
  yield np.frombuffer(b,'<f8')
def send(tau):
 u=np.ascontiguousarray(tau,dtype='<f8')
 assert u.shape==(29,)
 sys.stdout.buffer.write(u.tobytes());sys.stdout.buffer.flush()
