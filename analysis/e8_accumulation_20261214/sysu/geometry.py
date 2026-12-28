from judge import *
from moving_target import MovingTarget
def check():
    data={}
    for t in [2,8]:
        for k in range(3):
            cfg=read(P/f'cases/{t}-{k}.json')
            m=mj.MjModel.from_xml_path(str(P/cfg['model']));d=mj.MjData(m)
            d.qpos[:3]=[1.5,cfg['motion']['points'][0][1],.31]
            frames=[]
            target=MovingTarget(m,d,cfg['motion'])
            body=m.body('person_00').mocapid[0]
            for x in [2.5,3.7,5.0,5.9,6.1,6.3,6.5,7.3,8.4,9.5]:
                xy=target.xy[np.abs(target.xy[:,0]-x).argmin()]
                d.mocap_pos[body,:]=[*xy,0.]
                frames.append(np.r_[x,d.qpos,d.mocap_pos.flatten(),d.mocap_quat.flatten()])
            pix=visibility(P/cfg['model'],frames)
            data[f'{t}-{k}']=pix
            assert min(pix)==0 and max(pix)>0,(t,k,pix)
    assert reacquire([4,0,0]+[6]*6,np.ones(9,bool))[0]
    assert not reacquire([4,0,0]+[6]*6,np.zeros(9,bool))[0]
    for k in range(3):
        cfg=read(P/f'cases/7-{k}.json')
        m=mj.MjModel.from_xml_path(str(P/cfg['model']));d=mj.MjData(m)
        d.joint('stroke').qpos[0]=.012
        mj.mj_forward(m,d)
        hand=m.geom('right_contact_hand').id;key=m.geom('key').id
        d.qpos[:3]+=d.geom_xpos[key]-d.geom_xpos[hand]-[.083,0,0]
        mj.mj_forward(m,d)
        assert any({hand,key}==set(c.geom) for c in d.contact)
        data['7-'+str(k)]='static hand-cap contact, 12 mm; no controller tested'
    data['checks']='Static geometry and scorer branches, no task solver. Sampling along route is illustrative and not a timed control trajectory.'
    print(data);write(R/'checks.json',data)
if __name__=='__main__':check()
