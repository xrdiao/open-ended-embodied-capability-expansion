"""One capability dispatcher for Python and CLI; raw payloads stay in caller."""
from pathlib import Path
from contextvars import ContextVar
from contextlib import contextmanager
import hashlib,importlib.util,json,math,os,sys,time,uuid,subprocess
from .cap_types import Result,validate
from .cap_registry import Registry
from .cap_stream import CapabilityStream
from .motion import MotionGuard
from threading import RLock
from cap_contract import entry_file,fingerprint

_SUBGOAL=ContextVar("capability_subgoal",default=None)


@contextmanager
def capability_subgoal(key):
    """Use the same meaningful identifier across batches, frames and retries."""
    if not isinstance(key,str) or not key.strip() or len(key)>160:
        raise ValueError("provide a nonempty stable subgoal identifier")
    token=_SUBGOAL.set(key.strip())
    try:
        yield
    finally:
        _SUBGOAL.reset(token)


def locate_workspace(path=None):
    p=Path(path or os.environ.get('CAP_WORKSPACE') or Path.cwd()).resolve()
    for d in (p,*p.parents):
        if (d/'TASK.txt').is_file() and (d/'skills').is_dir() and (d/'interface.json').is_file():return d
    return None
def _summary(x):
    if hasattr(x,'shape') and hasattr(x,'tobytes'):
        return {'shape':list(x.shape),'dtype':str(x.dtype),'sha256':hashlib.sha256(x.tobytes()).hexdigest()}
    if isinstance(x,dict):return {str(k):_summary(v) for k,v in x.items()}
    if isinstance(x,(tuple,list)):
        if len(x)>12:
            return {'length':len(x),'sha256':hashlib.sha256(json.dumps(x,default=lambda v:repr(v)[:100],sort_keys=True).encode()).hexdigest()}
        return [_summary(v) for v in x]
    if isinstance(x,str):return {'text_length':len(x),'sha256':hashlib.sha256(x.encode()).hexdigest()}
    if x is None or isinstance(x,(bool,int)):return x
    if isinstance(x,float):return x if math.isfinite(x) else None
    return {'type':type(x).__name__}
def append(workspace,event):
    if workspace is None:return
    p=Path(workspace)/'evidence';p.mkdir(exist_ok=True);f=p/'capability_calls.jsonl'
    if not f.resolve().is_relative_to(Path(workspace).resolve()):raise ValueError('call log outside workspace')
    data=(json.dumps(event,ensure_ascii=False,separators=(',',':'),allow_nan=False)+'\n').encode()
    fd=os.open(f,os.O_APPEND|os.O_WRONLY|os.O_CREAT,0o600)
    try:
        if os.write(fd,data)!=len(data):raise OSError('short trace write')
    finally:os.close(fd)
def run_binding(workspace):
    if workspace is None:return {"run_kind":"offline"}
    try:
        j=json.loads((Path(workspace)/".ros_connection.json").read_text())
        stat=(Path("/proc")/str(int(j["pid"]))/"stat").read_text().rsplit(")",1)[1].split()
        if stat[0]=="Z" or stat[19]!=str(j["pid_start_ticks"]):return {"run_kind":"offline"}
        run=j["run"]
        return {"run":run,"run_kind":"practice" if run.startswith("practice_") else "formal","ros_domain_id":j["ros_domain_id"]}
    except (OSError,ValueError,KeyError,IndexError,TypeError):return {"run_kind":"offline"}
def event_base(name,entry_status,route,args):
    return dict(call_id=uuid.uuid4().hex,name=name,entry_status=entry_status,route=route,params_summary=_summary(args),pid=os.getpid(),time_ns=time.time_ns(),subgoal=_SUBGOAL.get())
def finish(workspace,event,started,status,reason=''):
    append(workspace,dict(event,phase='end',status=status,reason=str(reason)[:300],duration_ms=round((time.monotonic()-started)*1000,3)))
def load_entry(directory,card):
    f=entry_file(directory,card)
    key='_cap_'+hashlib.sha256((str(f)+hashlib.sha256(f.read_bytes()).hexdigest()).encode()).hexdigest()[:24]
    if key not in sys.modules:
        spec=importlib.util.spec_from_file_location(key,f);mod=importlib.util.module_from_spec(spec);sys.modules[key]=mod
        try:spec.loader.exec_module(mod)
        except BaseException:sys.modules.pop(key,None);raise
    return getattr(sys.modules[key],card['entry'].split(':')[1])
class CapabilitySession:
    def __init__(self,workspace,roots=None,owner=None):
        self.workspace=locate_workspace(workspace)
        if self.workspace is None:raise ValueError('capability calls require an authorized task workspace')
        self.roots=tuple(roots or [self.workspace/"skills"])
        self.registry=Registry(self.roots);self.state={};self.owner=owner
        self.streams=set();self.stream_lock=RLock();self.active_motion=None
    subgoal=staticmethod(capability_subgoal)

    def same_binding(self,event):
        bound=run_binding(self.workspace)
        return all(bound.get(k)==event.get(k) for k in ('run_kind','run','ros_domain_id'))

    @staticmethod
    def check_result(sig,result):
        if result.status in ('effective','degraded') and result.value is not None:
            validate(sig['output'],result.value)
        if result.status=='effective' and result.value is None:
            raise ValueError('missing declared output')

    @staticmethod
    def v2_arguments(sig,goal,args):
        if set(args)-{'inputs','params'}:
            raise ValueError('API 2 requires named inputs and params objects')
        inputs=args.get('inputs',{})
        params=args.get('params',{})
        fields=sig['inputs']|sig.get('optional',{})
        if not isinstance(inputs,dict) or not set(sig['inputs'])<=set(inputs) or not set(inputs)<=set(fields):
            raise ValueError('signature inputs mismatch')
        if not isinstance(params,dict) or not set(params)<=set(sig.get('params',{})):
            raise ValueError('signature params mismatch')
        validate(sig['goal'],goal)
        for key,value in inputs.items():
            validate(fields[key],value)
        for key,value in params.items():
            validate(sig['params'][key],value)
        return dict(goal=goal,inputs=inputs,params=params)

    def release_stream(self,stream):
        with self.stream_lock:
            self.streams.discard(stream)
            if self.active_motion is stream:
                self.active_motion=None

    def close_streams(self):
        with self.stream_lock:
            streams=tuple(self.streams)
        for stream in streams:
            stream.close()

    def open(self,name,goal,*,inputs=None,params=None,timeout_s=None):
        args=dict(inputs={} if inputs is None else inputs,params={} if params is None else params)
        try:
            directory,card,row=self.registry.get(name)
            if not row['unified'] or card['signature'].get('mode')!='stream':
                row=None
        except (KeyError,ValueError,TypeError,OSError):
            row=None
        sig=card['signature'] if row else {}
        event=event_base(name,row['entry_status'] if row else 'unknown','unified',dict(goal=goal,**args))
        event.update(run_binding(self.workspace))
        if row:
            try:event['implementation_sha256']=fingerprint(directory,card)
            except (ValueError,OSError):pass
        stream=CapabilityStream(self,name,event,sig)
        def begin(call):
            try:
                if row is None:
                    raise ValueError('no unified stream entry')
                checked=self.v2_arguments(sig,goal,args)
                if sig['motion'] and self.owner is not None and self.owner._motion_safety is not None:
                    owner=self.owner
                    if owner is None or owner._closed or owner._motion_active or owner._motion_safety is None or event['run_kind']=='offline':
                        raise ValueError('motion requires live RobotContext with configured public safety')
                    if timeout_s is None or not math.isfinite(timeout_s) or timeout_s<=0:
                        raise ValueError('motion requires a positive finite timeout_s')
                    with self.stream_lock:
                        if self.active_motion is not None:
                            raise ValueError('close the active motion stream first')
                        self.active_motion=stream
                    stream.guard=MotionGuard(owner._motion_safety,goal,timeout_s,stream._watchdog)
                    trip=stream.guard.check()
                    if trip is not None:
                        self.release_stream(stream)
                        return trip
                    stream.guard.thread.start()
                fn=load_entry(directory,card)
                call['invoked']=True
                stream.handle=fn(self.owner or self,**checked)
                if any(not callable(getattr(stream.handle,k,None)) for k in ('step','close')):
                    raise ValueError('stream factory must supply step and close')
                with self.stream_lock:
                    self.streams.add(stream)
                return Result('effective',{'stream_id':stream.stream_id})
            except Exception as exc:
                if stream.guard:
                    result=stream.guard.finish('protected',str(exc))
                    self.release_stream(stream)
                    return result
                self.release_stream(stream)
                return Result('rejected' if isinstance(exc,(ValueError,KeyError,TypeError)) else 'unknown',
                              reason=str(exc))
        result=stream._operate('open',begin,event['params_summary'])
        return stream if result.ok else result

    def call(self,name,goal,*,timeout_s=None,**params):
        t=time.monotonic();result=Result('unknown',reason='call incomplete');entry_status='unknown'
        try:d,card,row=self.registry.get(name);entry_status=row['entry_status']
        except (KeyError,ValueError,TypeError,OSError):d=card=row=None
        event=event_base(name,entry_status,'unified',dict(goal=goal,**params));event["invoked"]=False;event.update(run_binding(self.workspace))
        if row and row["unified"]:
            try:event["implementation_sha256"]=fingerprint(d,card)
            except (ValueError,OSError):pass
        append(self.workspace,dict(event,phase='start',status='unknown'))
        try:
            if row is None or not row['unified']:result=Result('rejected',reason='no unified entry')
            else:
                sig=card['signature']
                if sig.get('mode')=='stream':raise ValueError('use ctx.open for a stream')
                if sig.get('api')==2:
                    args=self.v2_arguments(sig,goal,params)
                else:
                    args=dict(goal=goal,**params);required=sig['inputs'];allowed=required|sig.get('optional',{})
                    if not set(required)<=set(args) or not set(args)<=set(allowed):raise ValueError('signature argument mismatch')
                    for k,v in args.items():validate(allowed[k],v)
                if timeout_s is not None and (not math.isfinite(timeout_s) or timeout_s<=0):raise ValueError('invalid timeout')
                if sig['motion']:
                    if self.owner is None or self.active_motion is not None:result=Result('rejected',reason='motion requires bound RobotContext without an active stream')
                    else:
                        event['invoked']=True
                        result=self.owner._invoke_cap_motion(name,load_entry(d,card),args,sig)
                else:
                    fn=load_entry(d,card);event['invoked']=True
                    value=fn((self.owner or self) if sig.get('api')==2 else self,**args)
                    result=value if isinstance(value,Result) else Result('unknown',reason='entry returned no explicit Result')
                if result.status in ('effective','degraded') and result.value is not None:validate(sig['output'],result.value)
                if result.status=='effective' and result.value is None:result=Result('unknown',reason='missing declared output')
                if timeout_s is not None and time.monotonic()-t>timeout_s:
                    if sig['motion'] and self.owner:self.owner._mark_recovery_required()
                    result=Result('timeout',reason='deadline exceeded; late result discarded, not a cancellation')
        except (ValueError,TypeError,KeyError) as ex:result=Result('rejected',reason=str(ex))
        except (TimeoutError,subprocess.TimeoutExpired) as ex:result=Result('timeout',reason=str(ex))
        except Exception as ex:result=Result('unknown',reason=type(ex).__name__+': '+str(ex))
        finally:
            event['result_summary']=_summary(result.value)
            finish(self.workspace,event,t,result.status,result.reason)
        return result
