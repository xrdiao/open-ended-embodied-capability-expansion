"""Workspace capability command. No discovery outside the task's authorized skills."""
import argparse,json,sys,time
from pathlib import Path
from dataclasses import asdict
from robot_runtime import Registry,CapabilitySession,artifact
from robot_runtime.cap_dispatch import locate_workspace,append,capability_subgoal
from robot_runtime.cap_registry import supplied_types
from robot_runtime.artifacts import record_artifact

def roots(ws):
    return [ws/'skills']
def main():
    p=argparse.ArgumentParser();p.add_argument('--workspace');sub=p.add_subparsers(dest='cmd',required=True)
    a=sub.add_parser('search');a.add_argument('need');a.add_argument('--input',action='append',default=[]);a.add_argument('--output');a.add_argument('--k',type=int,default=5);a.add_argument('--callable-only',action='store_true')
    a=sub.add_parser('describe');a.add_argument('name')
    a=sub.add_parser('plan');a.add_argument('target');a.add_argument('--have',action='append',default=[])
    a=sub.add_parser('artifact');a.add_argument('name');a.add_argument('--file',required=True)
    a.add_argument('--source',required=True);a.add_argument('--version',required=True)
    a.add_argument('--action',choices=('fetched','reused'),required=True)
    a=sub.add_parser('call');a.add_argument('name');a.add_argument('--goal',required=True,help='JSON or @workspace/file.json');a.add_argument('--inputs');a.add_argument('--params',default='{}');a.add_argument('--timeout',type=float);a.add_argument('--subgoal')
    a=sub.add_parser('resolve-artifact');a.add_argument('name')
    sub.add_parser('startup')
    args=p.parse_args();ws=locate_workspace(args.workspace)
    if ws is None:p.error('run inside authorized workspace')
    reg=Registry(roots(ws))
    try:
        if args.cmd=='search':
            out=reg.search(args.need,input_types=args.input,output_type=args.output,k=args.k,callable_only=args.callable_only,supplied=supplied_types(ws))
            append(ws,{"phase":"request","route":"retrieval","need":args.need[:300],"input_types":args.input,"output_type":args.output,"matches":[{"name":r["name"],"entry_status":r["entry_status"]} for r in out],"time_ns":time.time_ns()})
        elif args.cmd=='plan':
            out=reg.plan(args.target,supplied=[*supplied_types(ws),*args.have])
            append(ws,dict(phase='request',route='dependency_plan',target=args.target[:180],
                           no_provider=out['no_provider'],described_only=out['described_only'],time_ns=time.time_ns()))
        elif args.cmd=='artifact':
            out=record_artifact(ws,args.name,args.file,args.source,args.version,args.action)
        elif args.cmd=='resolve-artifact':
            out={'path':str(artifact(args.name,workspace=ws))}
        elif args.cmd=='describe':out=reg.get(args.name)[2]
        elif args.cmd=='startup':
            q=(ws/'TASK.txt').read_text();short=lambda r:{k:r[k] for k in ('name','entry_status','signature','validated_levels','example','unmet_dependencies')}
            out={'callable':[short(r) for r in reg.search(q,k=8,callable_only=True,supplied=supplied_types(ws))],'described':[short(r) for r in reg.search(q,k=8,supplied=supplied_types(ws)) if r['entry_status']=='described'][:5]}
            append(ws,{'phase':'request','route':'startup_retrieval','matches':[r['name'] for r in out['callable']+out['described']],'time_ns':time.time_ns()})
        else:
            def read(v):
                if v.startswith('@'):
                    f=(ws/v[1:]).resolve()
                    if not f.is_relative_to(ws):raise ValueError('input file outside workspace')
                    v=f.read_text()
                return json.loads(v)
            session=CapabilitySession(ws,roots(ws))
            _,card,_=reg.get(args.name)
            if card.get('signature',{}).get('api')==2:
                payload={'inputs':read(args.inputs or '{}'),'params':read(args.params)}
            elif args.inputs is not None:
                raise ValueError('--inputs requires an API 2 capability')
            else:
                payload=read(args.params)
            if args.subgoal:
                with capability_subgoal(args.subgoal):
                    result=session.call(args.name,read(args.goal),timeout_s=args.timeout,**payload)
            else:
                result=session.call(args.name,read(args.goal),timeout_s=args.timeout,**payload)
            out=asdict(result)|{'ok':result.ok}
        print(json.dumps(out,ensure_ascii=False,indent=2,allow_nan=False,default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v)))
    except (ValueError,KeyError,OSError,TypeError) as ex:
        print(json.dumps({'error':str(ex)},ensure_ascii=False));return 1
    return 0 if args.cmd!='call' or result.ok else 2
if __name__=='__main__':raise SystemExit(main())
