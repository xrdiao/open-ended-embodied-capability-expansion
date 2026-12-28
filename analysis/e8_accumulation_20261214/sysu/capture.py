"""Same optional execution evidence on both arms. No private data."""
import os,sys,hashlib,json
if os.getenv('ROBOT_PROGRAM_EVIDENCE') and hasattr(sys,'monitoring'):
    _api=sys.monitoring
    _root=os.path.realpath('work')+'/'
    _seen=set()
    _hashes={}
    _sink=os.path.join(os.environ['ROBOT_PROGRAM_EVIDENCE'],'invoked-'+str(os.getpid())+'.jsonl')
    def _track(code,offset):
        path=code.co_filename
        if not path.startswith('<'):
            path=os.path.realpath(path)
            if path.startswith(_root) and code.co_name!='<module>' and (path,code.co_firstlineno) not in _seen:
                _seen.add((path,code.co_firstlineno))
                try:
                    if path not in _hashes:
                        with open(path,'rb') as src:_hashes[path]=hashlib.sha256(src.read()).hexdigest()
                    with open(_sink,'a') as f:f.write(json.dumps([path[len(_root):],_hashes[path],code.co_qualname,code.co_firstlineno])+'\n')
                except OSError:pass
        return _api.DISABLE
    _api.use_tool_id(3,'evidence')
    _api.register_callback(3,_api.events.PY_START,_track)
    _api.set_events(3,_api.events.PY_START)
