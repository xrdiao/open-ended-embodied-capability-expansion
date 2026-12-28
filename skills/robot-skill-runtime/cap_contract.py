"""Dependency-free capability entry contracts; no execution or robot access."""
from pathlib import Path
import hashlib,json,re
TYPES={'Json','ObservationFrame','CloudSequence','PoseEstimate','LocalMap','Pose2D','PlanarPath','BaseCommand','MotionTarget','MotionOutcome'}
ENTRY=re.compile(r'^[A-Za-z_][A-Za-z0-9_.]*:[A-Za-z_][A-Za-z0-9_]*$')
NAME=re.compile(r'^[a-z0-9][a-z0-9-]{1,100}$')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def canonical(x):return json.dumps(x,sort_keys=True,ensure_ascii=False,separators=(',',':'),allow_nan=False).encode()
def check_fields(card):
    fields=set(card)&{'entry','signature'}
    if not fields:return
    if 'entry' not in card or 'signature' not in card:
        raise ValueError('entry and signature must be supplied together')
    if not isinstance(card['entry'],str) or not ENTRY.fullmatch(card['entry']):raise ValueError('entry must be module:function')
    s=card['signature']
    extras = {'api', 'mode', 'goal', 'params', 'observation'}
    if not isinstance(s,dict) or set(s)-({'inputs','optional','output','motion','dependencies','conditions','keywords'}|extras) or not {'inputs','output','motion'}<=set(s):raise ValueError('invalid signature fields')
    inp=s['inputs'];opt=s.get('optional',{})
    api=s.get('api',1)
    if type(api) is not int or api not in (1,2):raise ValueError('unsupported capability API')
    if not isinstance(inp,dict) or not isinstance(opt,dict) or set(inp)&set(opt):raise ValueError('invalid signature inputs')
    fields=(inp,opt)
    if api==1:
        if extras&set(s) or 'goal' not in inp:raise ValueError('legacy signature requires inputs.goal')
    else:
        mode=s.get('mode','run')
        if 'goal' in inp or 'goal' in opt or s.get('goal') not in TYPES or mode not in ('run','stream'):
            raise ValueError('API 2 separates goal from inputs and requires a valid mode')
        if (mode=='stream')!=('observation' in s) or mode=='stream' and s['observation'] not in TYPES:
            raise ValueError('stream requires an observation type')
        if s['motion'] and (mode!='stream' or s['goal']!='MotionTarget' or s['output']!='MotionOutcome' or s['observation'] not in {'Json','ObservationFrame','PoseEstimate'}):
            raise ValueError('API 2 motion requires a MotionTarget/MotionOutcome stream with stamped observations')
        params=s.get('params',{})
        if not isinstance(params,dict):raise ValueError('params must be a typed mapping')
        fields+= (params,)
    for group in fields:
        for k,v in group.items():
            if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*',k) or v not in TYPES:raise ValueError('invalid input type')
    if s['output'] not in TYPES or type(s['motion']) is not bool:raise ValueError('invalid output/motion')
    for key in ('dependencies','conditions','keywords'):
        seq=s.get(key,[])
        if not isinstance(seq,list) or any(not isinstance(x,str) or not x.strip() or len(x)>120 for x in seq):raise ValueError('invalid '+key)
    if any(not NAME.fullmatch(n) for n in s.get('dependencies',[])):raise ValueError('invalid dependency name')
def entry_file(directory,card):
    p=Path(directory).resolve();rel=card['entry'].split(':')[0].replace('.','/')+'.py';f=(p/rel).resolve()
    if not f.is_relative_to(p) or not f.is_file():raise ValueError('entry file absent or outside skill')
    return f
def fingerprint(directory,card):
    """Bind declaration and code/resource locks; exclude evidence and transient files."""
    d=Path(directory).resolve();entry_file(d,card)
    h=hashlib.sha256(canonical({'entry':card['entry'],'signature':card['signature'],'provides':card['provides'],'requires':card['requires']}))
    for name in sorted(set([d.name]+card['signature'].get('dependencies',[]))):
        root=(d.parent/name).resolve()
        if not root.is_relative_to(d.parent) or not root.is_dir():raise ValueError('dependency missing: '+name)
        for p in sorted(root.rglob('*')):
            rel=p.relative_to(root)
            if not p.is_file() or set(rel.parts)&{'evidence','__pycache__','.git','.pytest_cache','vendor','deps'} or p.suffix=='.pyc' or p.name=='CAPABILITY.json':continue
            if not p.resolve().is_relative_to(root):raise ValueError('out-of-tree dependency')
            h.update(str(Path(name)/rel).encode()+b'\0'+bytes.fromhex(sha(p)))
    return h.hexdigest()
def entry_availability(directory,card):
    if card.get('entry') and card.get('signature'):
        entry_file(directory,card)
        return 'callable','declared executable entry; validation scope is separate'
    return 'described','see SKILL.md for usage or method knowledge'
