#!/usr/bin/env python3
"""Audit the seven explicitly closed seats using archived evidence only."""
import base64
from collections import Counter
import csv
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent
SEATS = ROOT / "channel/seats"
NAMES = ("p01-0-o1", "p01-0-o2", "p01-0-c1", "p01-1-o1", "p01-1-o2", "p01-1-c1", "p08-0-o1")
SETTINGS = dict(model="gpt-6.2-sol",reasoningEffort="high",serviceTier="default")
CAMERAS = ("agentview","robot0_eye_in_hand")
RESTRICTED_REFERENCES = re.compile(r"/home/sysu|/home/lihe|/atest/|/private/|panda-freeze|"
                                   r"panda-pairing|franka_agent_trial|p08-expert|/manip/freeze|/manip/private")


def read(path):
    return json.loads(path.read_text())


def lines(path):
    with path.open() as f:
        return [json.loads(line) for line in f]


def table(name):
    with (ROOT/name).open(newline="") as f:
        return list(csv.DictReader(f))


def require(test, label):
    if not test:
        raise ValueError(label)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def file_sha(path):
    return sha(path.read_bytes())


def utc(stamp):
    return datetime.fromtimestamp(stamp,timezone.utc).isoformat(timespec="milliseconds")


def text_payload(response):
    messages=[x["text"] for x in response["contentItems"] if x["type"]=="inputText"]
    require(len(messages)==1,"expected one public text response")
    return json.loads(messages[0])


def read_pairs(seat, native):
    packets=[]
    for evt in native:
        if evt["event"] != "public_tool":
            continue
        n=evt["number"]
        require(n==len(packets)+1,f"{seat.name} tool numbering")
        req=seat/"inbox"/f"request-{n:04}.json"
        res=seat/"outbox"/f"response-{n:04}.json"
        request,response=read(req),read(res)
        require(set(request)=={"tool","arguments"} and request["tool"]==evt["tool"],
                f"{seat.name} request {n}")
        require(all(x["type"] in {"inputText","inputImage"} for x in response["contentItems"]),
                f"{seat.name} response {n} unexpected modality")
        payload=text_payload(response)
        require(not RESTRICTED_REFERENCES.search(json.dumps(request)) and
                not RESTRICTED_REFERENCES.search(json.dumps(payload)),f"{seat.name} private source reference {n}")
        packets.append((req,res,request,response,payload,evt))
    require(len(list((seat/"inbox").glob("request-*.json")))==len(packets)
            and len(list((seat/"outbox").glob("response-*.json")))==len(packets),
            f"{seat.name} unexpected extra packet")
    return packets


def native_receipt(name, seat, arm):
    d=seat/"private"
    rows=lines(d/"native.jsonl")
    launches=[r for r in rows if r["event"]=="launcher"]
    threads=[r for r in rows if r["event"]=="native_thread"]
    turns=[r for r in rows if r["event"]=="turn_start"]
    require(len(launches)==len(threads)==len(turns)==1,f"{name} native identity")
    thread, turn=threads[0],turns[0]
    terminal=read(d/"terminal.json")
    launch=read(ROOT/"receipts"/f"{name}-launch.json")
    require(launch["seat"]==name and launch["lihe"]["state"]==launch["sysu"]["state"]=="SUCCEEDED",
            f"{name} host dispatch receipts")
    require(launch["requested"]==dict(model="gpt-6.2-sol",effort="high",serviceTier="default"),f"{name} requested")
    require(launches[0]["arm"]==arm and thread["host"].startswith("lihe") and
            thread["request"]==turn["request"]==SETTINGS,f"{name} native request")
    visible=thread["returned"]
    require(all(visible[k]==v for k,v in SETTINGS.items()) and visible["modelProvider"]=="openai" and
            visible["cwd"]=="/scene" and not visible["instructionSources"],f"{name} native configuration")
    require(thread["native"]["codexHome"]=="/session" and terminal["status"]=="completed"
            and turn["id"]==terminal["id"] and all(r.get("id",turn["id"])==turn["id"] for r in rows),
            f"{name} turn identity")
    pairs=read_pairs(seat,rows)
    require(len(pairs)==terminal["calls"],f"{name} terminal count")
    tools=Counter(x[2]["tool"] for x in pairs)
    allowed={"O1":{"robot","shell","public_web"},"O2":{"robot","shell"},"C1":{"robot","public_web"}}[arm]
    require(set(tools)<=allowed,f"{name} tool boundary")
    files={p.name for p in (seat/"public").iterdir() if p.is_file()}
    robot="control.py" if name.startswith("p08") else "robot"
    require(files=={"network.py","sandbox_boot.py",robot},f"{name} public mount files")
    if arm=="O2":
        require(not list((seat/"net").iterdir()),f"{name} O2 external proxy present")
    public={filename:file_sha(seat/"public"/filename) for filename in sorted(files)}
    for filename, digest in public.items():
        source=ROOT/("manip/public" if filename=="control.py" else "channel/impl")/filename
        require(file_sha(source)==digest,f"{name} mounted public file {filename}")
    return pairs,rows,dict(thread=thread["identity"],turn=turn["id"],host=thread["host"],
        requested=thread["request"],returned=visible,terminal=terminal,program=launches[0]["path"],
        tool_counts=dict(tools),public_mount_files=public,allowed_tools=sorted(allowed),
        native_sha256=file_sha(d/"native.jsonl"),launch_sha256=file_sha(ROOT/"receipts"/f"{name}-launch.json"),
        request_sha256={req.name:file_sha(req) for req,*_ in pairs},
        response_sha256={res.name:file_sha(res) for _,res,*_ in pairs})


def verify_panda_inputs(name, seat, case, pairs):
    d=seat/"private"
    source=read(d/"result.json")
    formal=[r for r in lines(d/"trajectory.jsonl") if r["stage"]=="formal"]
    ctrl=[r["applied"] for r in formal if r["event"]=="control"]
    native_starts=[i for i,x in enumerate(pairs) if x[2]["tool"]=="robot" and
                  x[2]["arguments"]["operation"]=="start"]
    require(len(native_starts)==1,f"{name} number of formal starts")
    i=native_starts[0]
    _,response_file,_,response,visible,_=pairs[i]
    require(visible["phase"]=="formal" and visible["state"]==source["initial_robot_state"]
            and visible["remaining_control_steps"]==220 and visible["episode_closed"] is False,
            f"{name} public start state")
    images=[x for x in response["contentItems"] if x["type"]=="inputImage"]
    require(len(images)==2,f"{name} public start cameras")
    hashes={}
    for camera,img in zip(CAMERAS,images):
        uri=img["imageUrl"]
        require(uri.startswith("data:image/png;base64,"), f"{name} public camera encoding")
        digest=sha(base64.b64decode(uri.partition(",")[2],validate=True))
        require(digest==source["initial_images"][camera]["png_sha256"]==file_sha(
            ROOT/"panda-freeze"/f"libero_{case}"/"rgb"/f"initial-{camera}.png"),f"{name} public camera pairing")
        hashes[camera]=digest
    direct=[]
    shell=[]
    for _,_,req,reply,_,_ in pairs[i+1:]:
        if req["tool"]=="shell":
            shell.append(req["arguments"]["command"])
        if req["tool"]=="robot" and req["arguments"]["operation"]=="step" and reply["success"]:
            direct.extend(req["arguments"]["actions"])
    recorded_shell=[r["command"] for r in formal if r["event"]=="shell"]
    if name=="p01-0-o2":
        # The final late shell request is a recovery packet and is absent from physics.
        require(len(shell)==1 and "finish" in shell[0] and not recorded_shell,name+" late shell")
        shell=[]
    require(shell==recorded_shell,f"{name} formal shell commands")
    if not shell:
        require(direct[:len(ctrl)]==ctrl and len(direct)>=len(ctrl),f"{name} public action prefix")
    require(formal[-1]["time"]-formal[0]["time"]<1800,f"{name} formal budget")
    return dict(start_packet=response_file.name,public_first_png_sha256=hashes,
                formal_direct_requested=len(direct),formal_public_shell_batches=len(shell),
                formal_action_binding="execution trace and matching public shell commands" if shell else
                "recorded controls exactly match native request prefix")


def verify_p08_inputs(seat,pairs):
    private=seat/"private"
    formal=private/"plant/formal"
    status=read(private/"plant/seat-status.json")
    require(status==dict(formal_started=True,terminal_submission=True,practice_started=3),"P08 seat status")
    binding=read(formal/"binding.json")
    require(binding["manifest_sha256"]==file_sha(ROOT/"manip/private/frozen.json") and binding["verified"],
            "P08 frozen manifest")
    shell=[req["arguments"]["command"] for _,_,req,*_ in pairs if req["tool"]=="shell"]
    require(sum("r.call('start')" in c for c in shell)==1,"P08 public shell start")
    _,_,req,_,payload,_=pairs[23]
    require(req["tool"]=="shell" and "r.call('start')" in req["arguments"]["command"] and
            "delivery started" in payload.get("output",""),"P08 formal opening linkage")
    for n,step in ((26,1123),(28,1312)):
        _,_,req,resp,payload,_=pairs[n-1]
        require(req["arguments"]==dict(operation="frame",camera="overhead") and payload["step"]==step
                and len([x for x in resp["contentItems"] if x["type"]=="inputImage"])==1,"P08 formal public frame")
    require(pairs[28][2]["arguments"]=={"operation":"finish"} and
            pairs[28][4]==dict(terminal=True,step=1312),"P08 submission linkage")
    broker=lines(private/"broker.jsonl")
    require(broker[-1]["event"]=="broker_closed" and broker[-1]["reason"]=="solver_ended","P08 broker closed")
    minted={p.name:file_sha(p) for p in sorted((seat/"work").glob("ticket*.py"))}
    require(all(not RESTRICTED_REFERENCES.search((seat/"work"/name).read_text()) for name in minted),
            "P08 retained generated code used private source reference")
    return dict(formal_start_packet="request-0024.json",formal_finish_packet="request-0029.json",
                public_formal_image_packets={"response-0026.json":1123,"response-0028.json":1312},
                first_frames="three formal step-zero private captures independently reproduced; "
                             "public transcript does not contain a separate three-camera step-zero return",
                generated_work_sha256=minted,seat_status=status,binding_sha256=file_sha(formal/"binding.json"))


def o2_recovery(seat,pairs,rows):
    d=seat/"private"
    formal=[r for r in lines(d/"trajectory.jsonl") if r["stage"]=="formal"]
    physical_last=[r for r in formal if r.get("step")==161][0]
    result=formal[-1]
    require(result["success"] and physical_last["success_predicate"],"O2 original physics closure")
    require(pairs[24][4]["episode_closed"] and pairs[24][4]["state"]==physical_last["state"]
            and pairs[24][4]["remaining_control_steps"]==59,"O2 original closing action response")
    require(pairs[25][2]["arguments"]=={"operation":"finish"} and
            pairs[26][2]["tool"]=="shell" and "finish" in pairs[26][2]["arguments"]["command"],
            "O2 late closure packet requests")
    timeline=[]
    for index in (24,25,26):
        req,res,_,reply,payload,event=pairs[index]
        t1,t2=req.stat().st_mtime,res.stat().st_mtime
        if index>24:
            require(payload=={"phase":"closed","episode_closed":True} and len(reply["contentItems"])==1
                    and t2>t1>result["time"]+300,"O2 recovery must be outside closure window and status-only")
        timeline.append(dict(number=index+1,sysu_inbox_utc=utc(t1),sysu_outbox_utc=utc(t2),
                             native_public_tool_end_utc=utc(event["time"]),native_public_tool_s=event["duration"]))
    stderr=(d/"native-stderr.log").read_text()
    final=[r["item"]["text"] for r in rows if r["event"]=="agent_message"][-1]
    require("acknowledgment is still pending" in final and "cancelled before receiving a response" in stderr,
            "O2 model independently confirmed standalone finish")
    return dict(result_utc=utc(result["time"]),first_true_utc=utc(physical_last["time"]),
                service_expiry_by_archived_300s_rule_utc=utc(result["time"]+300),packets=timeline,
                independent_finish_ack_confirmed_in_native_output=False,
                native_final_message=final,native_stderr_sha256=file_sha(d/"native-stderr.log"),
                original_closed_state_from_packet_25=True,late_status_only=True,
                no_additional_formal_controls=True)


def main():
    ledger={(r["task"],r["case_id"],r["method"]):r for r in table("ledger.csv")}
    adjacent={(r["task"],r["case_id"]):r for r in table("side_by_side.csv")}
    frozen={(r["task"],r["case"]):r for r in read(ROOT/"frozen_conditions.json")}
    extracts={}
    resources=[]
    for prefix in ("panda","p08"):
        require((OUT/f"{prefix}-replay.exit").read_text().strip()=="0",f"{prefix} replay exit")
        for line in (OUT/f"{prefix}-replay.log").read_text().splitlines():
            if line.startswith("AUDIT "):
                row=json.loads(line[6:])
                if "seat" in row: extracts[row["seat"]]=row
                else: resources.append(row)
    result=[]
    recovery=None
    require(set(extracts)==set(NAMES),"replay seat set")
    for name in NAMES:
        item=SEATS/name
        task,index,arm=name.split("-")
        task,arm=task.upper(),arm.upper()
        case=f"spatial-0-{index}" if task=="P01" else "P08-0"
        packets,native_log,native=native_receipt(name,item,arm)
        if task=="P01":
            public=verify_panda_inputs(name,item,case,packets)
            terminal_path=item/"private/result.json"
        else:
            public=verify_p08_inputs(item,packets)
            terminal_path=item/"private/plant/formal/result.json"
        f=frozen[task,case]
        require(file_sha(ROOT/f["evidence"])==f["evidence_sha256"],f"{name} frozen index")
        r=extracts[name]
        evidence=read(terminal_path)
        table_row=ledger[task,case,arm]
        source_path=str(terminal_path.relative_to(ROOT))
        require(table_row["status"]=="complete" and table_row["native_id"]==native["thread"]
                and table_row["evidence"]==source_path and table_row["reason"]==evidence["reason"]
                and table_row["success"]==str(int(r["success"]))
                and int(table_row["physical_steps"])==r["controls"], f"{name} ledger linkage")
        require(adjacent[task,case][arm]==f"{int(r['success'])} | {source_path}",f"{name} side-by-side")
        require(file_sha(terminal_path)==r["result_sha256"],f"{name} archived result changed")
        result.append(dict(task=task,case=case,arm=arm,native=native,public=public,replay=r))
        if name=="p01-0-o2":
            recovery=o2_recovery(item,packets,native_log)
    require(len({x["native"]["thread"] for x in result})==len({x["native"]["turn"] for x in result})==7,
            "seven distinct native threads and turns")
    counts={}
    for task,arm in (("P01","O1"),("P01","O2"),("P01","C1"),("P08","O1")):
        rows=[x for x in result if (x["task"],x["arm"])==(task,arm)]
        counts[task+"/"+arm]=dict(valid=len(rows),successes=sum(x["replay"]["success"] for x in rows))
    denoms=[row for row in table("denominators.csv") if f'{row["task"]}/{row["method"]}' in counts]
    for row in denoms:
        expected=counts[f'{row["task"]}/{row["method"]}']
        require(all(int(row[k])==v for k,v in expected.items()), "audited denominator "+row["task"])
    pairs=[r for r in table("paired_comparisons.csv") if r["task"]=="P01" and
           {r["first"],r["second"]} <= {"O1","O2","C1"}]
    for p in pairs:
        a,b=p["first"],p["second"]
        ix={arm:{r["case"]:r["replay"]["success"] for r in result if r["task"]=="P01" and r["arm"]==arm}
            for arm in (a,b)}
        common=sorted(set(ix[a])&set(ix[b]))
        combined=[(ix[a][c],ix[b][c]) for c in common]
        require(p["cases"].split()==common and int(p["common"])==len(common) and
                int(p["first_only_success"])==combined.count((True,False)) and
                int(p["second_only_success"])==combined.count((False,True)) and
                int(p["ties"])==sum(x==y for x,y in combined),"P01 paired denominator")
    print(json.dumps(dict(seats=result,scope_counts=counts,denominator_rows=denoms,paired_rows=pairs,
                          o2_0_recovery=recovery,replay_resources=resources,
                          audited_control_total=sum(x["replay"]["controls"] for x in result)),
                     ensure_ascii=False,indent=2))


if __name__=="__main__":
    main()
