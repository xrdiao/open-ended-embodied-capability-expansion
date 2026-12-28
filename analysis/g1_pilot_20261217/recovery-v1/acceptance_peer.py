import json
import os
import ssl
import subprocess
import sys
import time
from http.server import ThreadingHTTPServer
from peer_server import ADDRESS, HERE, KEY_DIR, LOCK, PLAN, RAW, PeerAPI, write

class AcceptanceAPI(PeerAPI):
    def do_POST(self):
        self.connection.settimeout(25)
        if not self.authorised():
            self.answer({"error":"unauthorised"},403)
            return
        try:
            size=int(self.headers.get("Content-Length","0"))
            assert 0<size<=65536
            data=json.loads(self.rfile.read(size))
            if self.path=="/status":
                self.answer(self.status())
                return
            assert self.path=="/review"
            assert all((RAW/"dispatch"/f"{seat}.closed.json").is_file() for seat in PLAN),"Batch active"
            assert set(data)==PLAN,"Review keys do not match the planned attempts"
            for row in data.values():
                assert row["verdict"] in {"consistent","missing","no_delivery","facility_missing","inconsistent"}
                assert isinstance(row["note"],str) and 0<len(row["note"])<=2400
            with LOCK:
                review=HERE/"REPORT_REVIEW.json"
                if review.exists():
                    assert json.loads(review.read_text())==data,"Prior report review differs"
                else:
                    write(review,data)
                if not (HERE/"ACCEPTANCE_JOB.json").exists():
                    with (HERE/"acceptance.log").open("x") as log:
                        job=subprocess.Popen([sys.executable,"-B",str(HERE/"finalize_analysis.py")],
                                             cwd=HERE,stdin=subprocess.DEVNULL,stdout=log,
                                             stderr=subprocess.STDOUT,start_new_session=True)
                    write(HERE/"ACCEPTANCE_JOB.json",dict(pid=job.pid,at=time.time()))
            self.answer(self.status())
        except (AssertionError,ValueError,KeyError) as error:
            self.answer({"error":type(error).__name__,"detail":str(error)},409)

    def status(self):
        for name in ("FINAL_RECEIPT.json","ACCEPTANCE_FAILURE.json","ACCEPTANCE_JOB.json"):
            record=HERE/name
            if record.is_file():
                return {name:json.loads(record.read_text())}
        return {"waiting_for_reports":True}

if __name__=="__main__":
    os.umask(0o077)
    server=ThreadingHTTPServer((ADDRESS,0),AcceptanceAPI)
    context=ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.minimum_version=ssl.TLSVersion.TLSv1_2
    context.load_cert_chain(KEY_DIR/"cert.pem",KEY_DIR/"key.pem")
    server.socket=context.wrap_socket(server.socket,server_side=True)
    write(RAW/"dispatch"/"acceptance-listener.json",dict(address=ADDRESS,port=server.server_port,pid=os.getpid(),started=time.time()))
    server.serve_forever()
