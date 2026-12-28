"""Private class-sorting outcome evaluator, retained thresholds."""
import numpy as np
import mujoco as mj

CLASSES={'books':('item_01','item_06'),'tins':('item_04','item_08')}

def sort_review(m,meta,d,trace):
    final=d['final']['items'];names=tuple(n for a in CLASSES.values() for n in a)
    bins={v['name']:v for v in meta['containers']}
    def mat(q):
        r=np.empty(9);mj.mju_quat2Mat(r,np.asarray(q,dtype=float));return r.reshape(3,3)
    def bounds(n,t):
        row=final[n];b=m.body(n).id
        yaw=t['yaw_rad'];c,s=np.cos(yaw),np.sin(yaw)
        W=np.array([[c,s,0],[-s,c,0],[0,0,1.]])
        origin=np.array([*t['center'],0.]);br=mat(row['quaternion_wxyz'])
        lower=[];upper=[]
        for i in range(m.ngeom):
            if int(m.geom_bodyid[i])!=b or not (m.geom_contype[i] or m.geom_conaffinity[i]):continue
            R=W@br@mat(m.geom_quat[i])
            x=W@(np.asarray(row['center_m'])+br@m.geom_pos[i]-origin)
            sz=m.geom_size[i]
            if m.geom_type[i]==mj.mjtGeom.mjGEOM_BOX:e=np.abs(R)@sz
            elif m.geom_type[i]==mj.mjtGeom.mjGEOM_CYLINDER:e=sz[0]*np.sqrt(np.maximum(0,1-R[:,2]**2))+sz[1]*abs(R[:,2])
            else:raise ValueError('unsupported collision geometry')
            lower.append(x-e);upper.append(x+e)
        lo=np.min(lower,axis=0);hi=np.max(upper,axis=0)
        half=np.asarray(t['inner_half_size'])
        margin=float(min(np.min(lo[:2]+half),np.min(half-hi[:2])))
        return {'inside_horizontal':margin>=-.002,'horizontal_margin_m':margin,'bottom_z_m':float(lo[2]),'top_z_m':float(hi[2])}
    geometry={n:{b:bounds(n,t) for b,t in bins.items()} for n in names}
    def supported(n,b,visited=()):
        if n in visited:return False
        if b+'_bottom' in final[n]['contacts']:return True
        for other in names:
            if other==n or not geometry[other][b]['inside_horizontal']:continue
            if final[other]['center_m'][2]>=final[n]['center_m'][2]:continue
            if any(c.startswith(other+'_') for c in final[n]['contacts']) and supported(other,b,(*visited,n)):return True
        return False
    placed={}
    for n in names:
        placed[n]=next((b for b,t in bins.items() if geometry[n][b]['inside_horizontal']
            and geometry[n][b]['bottom_z_m']>=t['bottom_top_z']-.004 and supported(n,b)),None)
    a,b=tuple(bins)
    assignments=[{'books':a,'tins':b},{'books':b,'tins':a}]
    scores=[sum(placed[n]==assignment[k] for k,ns in CLASSES.items() for n in ns) for assignment in assignments]
    best=assignments[int(np.argmax(scores))]
    window=[x for x in trace if x['sim_s']>=d['sim_seconds']-2.]+[d['final']]
    span=window[-1]['sim_s']-window[0]['sim_s']
    stability={}
    for n in names:
        rows=[x['items'][n] for x in window]
        pos=np.asarray([x['center_m'] for x in rows])
        stability[n]={'position_drift_m':float(np.max(np.linalg.norm(pos-pos[0],axis=1)))}
    stable=span>=1.5 and all(x['position_drift_m']<=.006 for x in stability.values())
    dropped=[n for n in names if final[n]['below_table']]
    criteria={'all_four_correctly_sorted':max(scores)==len(names),'supported_in_bins':all(placed.values()),'stable_positions':stable,'no_objects_below_table':not dropped}
    return {'result':'PASS' if all(criteria.values()) else 'FAIL','criteria':criteria,'best_class_assignment':best,'sorted_count':max(scores),'total':len(names),'actual_supported_bin':placed,'geometry':geometry,'stability_window_s':span,'stability':stability,'dropped':dropped,'object_motion':d['object_motion'],'robot_environment_contact_samples':d.get('robot_environment_contact_samples',{}),'robot_inter_arm_contact_samples':d.get('robot_inter_arm_contact_samples'),'sim_seconds':d['sim_seconds']}
