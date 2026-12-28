import sys,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'panda_minimal_20261218'))
from manual_grasp_check import StorageEnv,mj,try_grasp
import manual_grasp_check as g
from concurrent.futures import ProcessPoolExecutor
g.SCENE=Path(sys.argv[1]).resolve()
angles=json.loads(sys.argv[2])
# Headless checks skip image generation only. Lower item tested after removing upper.
class Dummy:
    def __init__(self,*a,**kw): pass
    def close(self): pass
mj.Renderer=Dummy
StorageEnv._refresh_images_and_raw=lambda e:setattr(e,'_images',{})
orig=StorageEnv.__init__
def init(e,*a,**kw):
    orig(e,*a,**kw)
    if current==6:
        e.d.joint('item_07_free').qpos[0]=2.
        mj.mj_forward(e.m,e.d)
StorageEnv.__init__=init
def test(pair):
    global current
    st,current=pair
    n=f'item_{current:02}'
    angle=angles[st]
    yaw=[0,35,0,0,0,-32,-18,-18][current]+angle-90
    z=[0,.112,.14,.112,.13,.112,.108,.132][current]
    for dy in ([90-yaw,-90-yaw,-yaw,180-yaw,45-yaw,-45-yaw] if current in (3,4) else [0,180,90,270]):
        ok,info=try_grasp(st,n,yaw+dy,z)
        if ok and not info["rejected"]: break
    return dict(state=st,item=n,ok=bool(ok and not info['rejected']),lift_m=float(info.get('lifted',0)))
if __name__=='__main__':
    with ProcessPoolExecutor(5) as pool:
        print(json.dumps(list(pool.map(test,[(s,i) for s in range(len(angles)) for i in range(1,8)]))))
