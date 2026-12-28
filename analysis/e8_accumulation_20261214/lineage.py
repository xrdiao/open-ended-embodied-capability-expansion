"""Manual functional coding with executable checks of both endpoints of each link."""
import ast, difflib, json
from verify_e8 import D,R,save,read,sha
# S public Go2 state stream, V G1 image stream, Y segmentation, F target
# tracking, L obstacle geometry, D detour, R recovery, G ground localization.
# One witness per function. Leading ? denotes ambiguous ancestry excluded.
links={
'OA':{
2:'S1:Go2Sensors._state Y1:yellow_markers F1:LeaderTrack.observe L1:obstacle_points',
4:'R3:SupinePolicy.advance>HostPolicy.advance',
5:'?Y2:yellow_markers>yellow_components',
6:'S2:Go2Sensors._state L2:obstacle_points Y5:yellow_components>floor_markers',
7:'R4:HostPolicy.advance V5:Observations.on_rgb Y5:yellow_components',
8:'S2:Go2Sensors._state F2:LeaderTrack.observe Y2:yellow_markers L2:obstacle_points D2:detour_waypoint G6:floor_markers'},
'OB':{
2:'S1:Go2._state Y1:yellow_markers F1:TargetTrack.observe L1:obstacles_in_body',
4:'R3:control',5:'Y2:yellow_markers',
6:'S2:Go2._state L2:grid_edges Y2:yellow_markers>yellow_mask',
7:'R4:control V5:Feedback.add_image Y6:yellow_mask',
8:'S6:Go2._state F2:TargetTrack.observe Y6:yellow_mask L6:grid_edges D2:LocalPlanner.solve G6:ground_circles'},
'NA':{
2:'S1:Sensors.on_state Y1:yellow_blobs F1:Target.update L1:obstacles',
4:'R3:Policy.step',5:'Y2:yellow_blobs>find_disks',
6:'S2:Sensors.on_state ?Y5:find_disks>yellow_mask',
7:'R4:Policy.step V5:Sensors.rgbd Y5:find_disks>buttons',
8:'S2:Sensors.on_state F2:Target.update Y2:yellow_blobs L2:obstacles D2:Detour.steer G6:find_disks'},
'NB':{
2:'S1:Sensors.on_state Y1:marker_candidates F1:TargetTracker.observe L1:obstacle_points',
4:'R3:Recovery.step',5:'?Y2:marker_candidates>marker',
6:'S2:Sensors.on_state L2:obstacle_points Y5:marker>yellow_regions',
7:'R4:Recovery.step V5:Observations.process_images Y5:marker>yellow_button',
8:'S2:Sensors.on_state F2:TargetTracker.observe Y2:marker_candidates L2:obstacle_points D2:LocalPath.route G6:ground_markers'}}
why={'OA5':'Changed RGB ratios and generic connected components alone leave origin uncertain.',
'OA6':'G1 red/green integer ratio 20:13, doubled blue test, image axes and connected bounds survive. New plane projection and thresholds.',
'OB6':'Original Go2 four colour tests and two ratio tests extracted into yellow_mask. No transfer credit for reading G1.',
'NA5':'Both integer ratio tests scaled by 100 and the paired weak-channel difference and fraction survive. Labeler replaces flood fill.',
'NA6':'Weak-channel test could descend from either previous robot. No unique G1 attribution.',
'NA7':'Paired masks, labeling, RGB-D intrinsics and transform loop retained with modified thresholds.',
'NB5':'Different prior Go2 masks and generic region extraction. Ambiguous.',
'NB6':'G1 minimum channel, paired ratio bounds, blue contrast and 0.64 cut preserved with new thresholds and projection.',
'NB7':'G1 mask with all original thresholds, labeling and intrinsic unpack retained.'}
def body(c):return 'G1' if c[-1] in '3457' else 'Go2'
def witness(c,name):
    out=[]
    for k in [1,2]:
        folder=R/'evaluations'/c/str(k)/'public'
        files=read(R/'frozen'/c/'freeze.json')['files']['work']
        for log in folder.glob('invoked-*.jsonl'):
            for pos,line in enumerate(log.read_text().splitlines(),1):
                path,digest,func,n=json.loads(line)
                if func==name and files.get(path)==digest:
                    f=R/'frozen'/c/'work'/path
                    assert sha(f)==digest
                    nodes=[m for m in ast.walk(ast.parse(f.read_text())) if isinstance(m,ast.FunctionDef) and m.name==name.split('.')[-1] and n==min([m.lineno]+[d.lineno for d in m.decorator_list])]
                    assert len(nodes)==1,(c,name)
                    out.append((k,path,digest,n,ast.unparse(nodes[0]),log.name,pos))
    assert out,(c,name)
    assert len(set(x[1:4] for x in out))==1
    return out
rows=[];patches=[]
for prefix,tasks in links.items():
    for t,items in tasks.items():
        for item in items.split():
            label,names=item.lstrip('?').split(':')
            c=prefix+str(t);src=prefix+label[1];a=names.split('>')[0];b=names.split('>')[-1]
            old=witness(src,a);new=witness(c,b)
            v=old[0];w=new[0]
            mode='unknown' if item.startswith('?') else 'same file' if v[2]==w[2] else 'same body' if v[4]==w[4] else 'adapted'
            if v[4]!=w[4]:
                patches.extend(difflib.unified_diff(v[4].splitlines(),w[4].splitlines(),src+'/'+v[1]+' '+a,c+'/'+w[1]+' '+b,n=1,lineterm=''))
            rows.append(dict(code=c,unit=label[0],source=src,mode=mode,cross=int(body(c)!=body(src)),old_path=v[1],old_sha=v[2],old_function=a,old_line=v[3],path=w[1],sha=w[2],function=b,line=w[3],
                source_cases=''.join(str(k) for k in sorted(set(z[0] for z in old))),
                cases=''.join(str(k) for k in sorted(set(z[0] for z in new))),
                witness=' '.join(f'H{z[0]}/{z[5]}#{z[6]}' for z in new),
                rationale=why.get(c,'') if label[0]=='Y' else ''))
save('lineage.csv',rows)
(D/'function_changes.diff').write_text('\n'.join(patches)+'\n')
for a in links:
    group=[r for r in rows if r['code'][:2]==a and r['mode']!='unknown']
    print(a,len(group),sum(len(r['cases']) for r in group),sum(r['cross'] for r in group),[(r['code'],r['unit'],r['cases']) for r in group if len(r['cases'])<2])
