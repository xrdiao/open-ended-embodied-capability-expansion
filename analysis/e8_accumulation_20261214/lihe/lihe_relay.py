#!/usr/bin/env python3
"""Broader filesystem and LAN permissions stay in this research-side process."""
import os
import argparse
import base64
import concurrent.futures
import hashlib
import http.client
import json
from pathlib import Path
import shutil
import sys
import tarfile
import time
import urllib.error
import urllib.request

from bridge_common import MUTABLE, dump, iso, pack, read, unpack

ROOT = Path(__file__).resolve().parent.parent
ENDPOINT = os.environ["OCE_SYSU_HOST"] + ":56877"
IDS = ('CHECK','N1','W1','W2','N2','N3','W3')
PUBLIC_ACTIONS = ('status','dev','practice','candidate','ready','replay')


class Remote:
    def __init__(self):
        self.auth = 'Bearer '+(ROOT/'.relay-token').read_text().strip()

    def fetch(self, path, destination=None):
        request = urllib.request.Request('http://'+ENDPOINT+path,
                                         headers={'Authorization':self.auth})
        with urllib.request.build_opener(urllib.request.ProxyHandler({})).open(request,timeout=10) as response:
            if destination:
                with destination.open('wb') as file:
                    shutil.copyfileobj(response,file,1024*1024)
            else:
                return json.load(response)

    def submit(self, code, meta, bundle):
        path = f'/{code}/{meta["id"]}/result'
        # Recover this exact id if submitting the bundle leaves an uncertain receipt.
        headers = {'Authorization':self.auth,
                   'X-E3-Job':base64.b64encode(json.dumps(meta).encode()).decode(),
                   'Content-Length':str(bundle.stat().st_size if bundle else 0)}
        connection = http.client.HTTPConnection(ENDPOINT,timeout=45)
        try:
            if bundle:
                with bundle.open('rb') as body:
                    connection.request('POST','/'+code,body=body,headers=headers)
            else:
                connection.request('POST','/'+code,body=b'',headers=headers)
            response = connection.getresponse()
            accepted = json.loads(response.read())
            if not accepted.get('accepted'):
                return accepted
        except Exception as exc:
            print(iso(),'UNCERTAIN',code,meta['id'],type(exc).__name__,str(exc),flush=True)
        finally:
            connection.close()
        while True:
            try:
                result = self.fetch(path)
                if not result.get('pending'):
                    return result
            except Exception as exc:
                print(iso(),'POLL',code,meta['id'],type(exc).__name__,str(exc),flush=True)
            time.sleep(1)


def execute(directory, code, meta, name, public):
    work = ROOT/'evidence'/'relay'/code/meta['id']
    work.mkdir(parents=True, exist_ok=True)
    dump(work/'request.json',meta)
    bridge = directory/'.bridge' if public else work
    result_path = bridge/(name+'.result.json')
    result = None
    try:
        command = meta['action']
        bundle = None
        if command in ('dev','practice','candidate','ready','freeze','replay','first','reuse','restore') and not meta.get('no_upload'):
            bundle = work/'input.tar'
            pack(bundle,directory,MUTABLE)
        result = Remote().submit(code,meta,bundle)
        if result.get('log'):
            Remote().fetch(f'/{code}/{meta["id"]}/log',work/'process.log')
            if public:
                shutil.copyfile(work/'process.log',bridge/(name+'.log'))
        if result.get('artifact'):
            archive = work/'output.tar'
            Remote().fetch(f'/{code}/{meta["id"]}/artifact',archive)
            if public:
                unpack(archive,directory,(*MUTABLE,'evidence'))
    except Exception as exc:
        result = {'error':str(exc),'error_type':type(exc).__name__,'remote_result':result}
    dump(work/'result.json',result)
    if public:
        dump(result_path,result)
    print(iso(),code,meta['id'],result.get('error',result.get('exit_code','ok')),flush=True)
    return result


def supervise():
    seen = set()
    jobs = {}
    executor = concurrent.futures.ThreadPoolExecutor(8)
    while True:
        for key, future in list(jobs.items()):
            if future.done():
                del jobs[key]
        for directory in sorted((ROOT/'sessions').glob('*')):
            if not directory.is_dir() or directory.is_symlink():
                continue
            mode, _, code = directory.name.partition('-')
            if mode not in ('solve','reuse','prep') or code not in IDS:
                continue
            bridge = directory/'.bridge'
            if not bridge.is_dir() or bridge.is_symlink() or code in jobs:
                continue
            for request in sorted(bridge.glob('*.request.json'),key=lambda p:p.stat().st_mtime_ns):
                name = request.name.split('.')[0]
                key = (directory.name,name)
                if key in seen or (bridge/(name+'.result.json')).exists():
                    continue
                seen.add(key)
                try:
                    if request.is_symlink():
                        continue
                    meta = read(request)
                    if not meta or meta['action'] not in PUBLIC_ACTIONS:
                        continue
                    if (mode == 'reuse') != (meta['action'] == 'replay') and meta['action'] != 'status':
                        dump(bridge/(name+'.result.json'),{'error':'Use the entry point for this session phase'})
                        continue
                    if not all(isinstance(x,str) for x in meta.get('argv',[])):
                        raise ValueError('invalid invocation')
                    if len(name) != 32 or set(name)-set('0123456789abcdef'):
                        raise ValueError('invalid request id')
                    meta['id'] = f'{mode}-{name}'
                    meta['requested_at'] = request.stat().st_mtime
                    control = ROOT/'evidence'/'control'/(code+'.json')
                    if meta['action'] != 'status' and not control.is_file():
                        seen.remove(key)
                        continue
                    jobs[code] = executor.submit(execute,directory,code,meta,name,True)
                    break
                except (OSError,ValueError,KeyError,TypeError) as exc:
                    dump(bridge/(name+'.result.json'),{'error':str(exc)})
        time.sleep(.2)


def initialize():
    control('CHECK','baseline','e3-baseline-v1')
    source = ROOT/'evidence'/'relay'/'CHECK'/'e3-baseline-v1'/'output.tar'
    with tarfile.open(source) as archive:
        for code in IDS:
            mode = 'prep' if code == 'CHECK' else 'solve'
            dest = ROOT/'sessions'/f'{mode}-{code}'
            dest.mkdir(exist_ok=True)
            unpack(source,dest)
            for name in (*MUTABLE,'evidence','.bridge'):
                (dest/name).mkdir(exist_ok=True)
            shutil.copyfile(ROOT/'harness'/'session',dest/'session')
            (dest/'session').chmod(0o755)
    groups = {}
    for code in IDS:
        mode = 'prep' if code == 'CHECK' else 'solve'
        dest = ROOT/'sessions'/f'{mode}-{code}'
        listing = {str(p.relative_to(dest)):digest(p) for p in sorted(dest.rglob('*'))
                   if p.is_file() and not p.is_symlink()}
        groups[code] = listing
    assert len({json.dumps(m,sort_keys=True) for m in groups.values()}) == 1
    dump(ROOT/'initial-lihe-resources.json',{'files_sha256':groups['CHECK'],'identical':list(groups),
          'verified_at_utc':iso(),'lihe_clock_epoch':time.time(),'sysu_health':Remote().fetch('/health')})
    print('All public roots equal:', *groups)


def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as file:
        for block in iter(lambda:file.read(1024*1024),b''):
            h.update(block)
    return h.hexdigest()


def control(code, action, identifier, **parameters):
    directory = ROOT/'sessions'/('prep-CHECK' if code == 'CHECK' else 'solve-'+code)
    phase = parameters.get('phase')
    if action == 'arm':
        flags = ROOT/'evidence'/'control'
        flags.mkdir(exist_ok=True)
        parameters['requested_at'] = parameters['accepted']
    result = execute(directory,code,{'id':identifier,'action':action,'requested_at':time.time(),**parameters},identifier,False)
    if action == 'arm' and not result.get('error'):
        dump(flags/(code+'.json'),{'phase':phase,'accepted':parameters['accepted'],'receipt':result})
    return result


def prepare_reuse(code):
    directory=ROOT/'sessions'/('reuse-'+code)
    directory.mkdir(exist_ok=True)
    origin=ROOT/'evidence'/'relay'
    unpack(origin/'CHECK/e3-baseline-v1/output.tar',directory)
    unpack(origin/code/f'e3-{code}-retrieve-frozen-v1'/'output.tar',directory)
    frozen=read(directory/'freeze.json')
    # Give only the public invocation and payload to the new session.
    (directory/'freeze.json').unlink()
    dump(directory/'REPLAY.json',{'entry':frozen['entry']['argv'],'gpu':frozen['entry']['gpu']})
    for name in ('evidence','.bridge'):
        (directory/name).mkdir(exist_ok=True)
    shutil.copy2(ROOT/'harness/session',directory/'session')
    (directory/'session').chmod(0o755)


if __name__ == '__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('action')
    parser.add_argument('code',nargs='?')
    parser.add_argument('id',nargs='?')
    parser.add_argument('params',nargs='?',default='{}')
    args=parser.parse_args()
    if args.action == 'serve':
        supervise()
    elif args.action == 'initialize':
        initialize()
    elif args.action == 'prepare-reuse':
        prepare_reuse(args.code)
    elif args.action == 'health':
        print(Remote().fetch('/health'))
    else:
        answer=control(args.code,args.action,args.id,**json.loads(args.params))
        print(json.dumps(answer,ensure_ascii=False,indent=2))
        sys.exit(bool(answer.get('error')))
