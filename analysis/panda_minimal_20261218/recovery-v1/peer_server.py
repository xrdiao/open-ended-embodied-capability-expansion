from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import hashlib
from hash_compat import file_sha256
import sys
import hmac
import json
import os
from pathlib import Path
import re
import ssl
import subprocess
import threading
import time

HERE=Path(__file__).resolve().parent
RAW=HERE.parents[3]/"oce-panda-minimal-20261218"
KEY_DIR=HERE/"private-link"
ADDRESS=os.environ["OCE_SYSU_HOST"]
PEER=os.environ["OCE_LIHE_HOST"]
PLAN=set(json.loads((HERE.parent/"SEATS.json").read_text())["order"])
TOKEN=(KEY_DIR/"token").read_text()
LOCK=threading.Lock()
REQUEST=re.compile(r"^[A-Za-z0-9_-]{1,48}$")

def write(path,data):
    tmp=path.with_name(f".{path.name}.{threading.get_ident()}.tmp")
    tmp.write_text(json.dumps(data,ensure_ascii=False,indent=2)+"\n")
    tmp.replace(path)

def system(args, cwd=HERE, data=""):
    base = HERE.parent if args[0] == "device.py" else HERE
    p=subprocess.run(["/usr/bin/python3","-B",str(base/args[0]),*args[1:]],cwd=cwd,input=data,text=True,
                     capture_output=True,timeout=12)
    try:
        public=json.loads(p.stdout)
    except json.JSONDecodeError:
        public={"error":p.stderr.strip()[-2000:] or "Device did not return a structured receipt"}
    return p,public

def available():
    with Path("/proc/meminfo").open() as stream:
        return int(next(line.split()[1] for line in stream if line.startswith("MemAvailable:")))

class PeerAPI(BaseHTTPRequestHandler):
    def answer(self,data,status=200):
        payload=json.dumps(data,ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header("Content-Type","application/json")
        self.send_header("Content-Length",str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def authorised(self):
        return self.client_address[0]==PEER and hmac.compare_digest(self.headers.get("Authorization",""),"Bearer "+TOKEN)

    def do_POST(self):
        self.connection.settimeout(30)
        if not self.authorised():
            self.answer({"error":"unauthorised"},403)
            return
        try:
            if self.path.startswith("/archive/"):
                self.archive(self.path.rsplit("/",1)[1])
                return
            size=int(self.headers.get("Content-Length","0"))
            assert 0<size<=65536
            data=json.loads(self.rfile.read(size))
            if self.path=="/health":
                self.answer(dict(memory_available_kb=available(), load=os.getloadavg()[0], at=time.time()))
                return
            seat=data["seat"]
            assert seat in PLAN
            if self.path=="/device":
                self.device(seat,data)
                return
            assert self.path in ("/state","/admit","/close")
            kind=self.path[1:]
            p,result=system(["control_r2.py",kind,seat],data=json.dumps(data.get("record",{})))
            self.answer(result,200 if p.returncode==0 else 409)
        except (ValueError,KeyError,AssertionError,subprocess.SubprocessError) as exc:
            self.answer(dict(error=type(exc).__name__,detail=str(exc)[:2000]),400)
        except (BrokenPipeError,ConnectionResetError):
            pass

    def device(self,seat,data):
        number=data["index"]
        op=data["operation"]
        req=data["request"]
        cmd=data.get("command","")
        assert re.fullmatch(r"[0-9]{4,}",number) and op in ("shell","robot","result","submit")
        assert REQUEST.fullmatch(req) and isinstance(cmd,str) and len(cmd)<=5600
        if op=="result":
            cmd=""
        tag=f'{seat}-{number}-'+("lookup" if data.get("lookup") else "call")
        dest=RAW/"dispatch"/f'{tag}.direct.json'
        with LOCK:
            if dest.exists():
                previous=json.loads(dest.read_text())
                assert previous["request"]==req and previous["operation"]==op
                self.answer(previous)
                return
            when=time.time()
            p,public=system(["device.py",op,req],cwd=RAW/("device-"+seat),data=cmd)
            record=dict(receipt=tag,request=req,operation=op,accepted_at=when,completed_at=time.time(),
                        rc=p.returncode,public=public)
            write(dest,record)
        self.answer(record)

    def archive(self,seat):
        size=int(self.headers.get("Content-Length","0"))
        sha=self.headers.get("X-Archive-SHA256")
        assert seat in PLAN and 0<size<=536870912 and re.fullmatch(r"[0-9a-f]{64}",sha or "")
        dest=RAW/"native"/(seat+".tar.gz")
        tmp=dest.with_name(f".{dest.name}.{threading.get_ident()}.tmp")
        checksum=hashlib.sha256()
        try:
            with tmp.open("xb") as stream:
                while size:
                    chunk=self.rfile.read(min(size,1048576))
                    assert chunk,"Short archive upload"
                    stream.write(chunk)
                    checksum.update(chunk)
                    size-=len(chunk)
            assert checksum.hexdigest()==sha,"Archive checksum mismatch"
            if dest.exists():
                with dest.open("rb") as previous:
                    assert file_sha256(previous)==sha,"Archive already exists with a different digest"
            else:
                tmp.replace(dest)
            self.answer(dict(path=str(dest),sha256=sha))
        finally:
            tmp.unlink(missing_ok=True)

if __name__=="__main__":
    os.umask(0o077)
    server=ThreadingHTTPServer((ADDRESS,int(sys.argv[1]) if len(sys.argv)>1 else 0),PeerAPI)
    context=ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.minimum_version=ssl.TLSVersion.TLSv1_2
    context.load_cert_chain(KEY_DIR/"cert.pem",KEY_DIR/"key.pem")
    server.socket=context.wrap_socket(server.socket,server_side=True)
    write(RAW/"dispatch"/"peer-listener.json",dict(address=ADDRESS,port=server.server_port,pid=os.getpid(),started=time.time()))
    server.serve_forever()
