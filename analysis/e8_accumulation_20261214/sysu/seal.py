from cases import *
from datetime import datetime,timezone
import tarfile
A=BASE/'analysis/e8_accumulation_20261214'
def freeze():
    assert not (A/'PROTOCOL.json').exists()
    assert sha(R/'harnesses.tgz')=='537a91a3380f50f1585c79739bc58bd4385d6463645fb414771de839cc875841'
    with tarfile.open(R/'harnesses.tgz') as tar:tar.extractall(R/'lihe',filter='data')
    assert json.loads((R/'lihe/e8/dry.json').read_text())['status']=='PASS'
    assert len(list((P/'cases').glob('*.json')))==24
    for code in ['OA','NA','OB','NB']:
        assert not any((R/'run-state').glob(code+'*.json'))
    hashes={}
    for path in [P/'infrastructure',P/'robots',P/'cases',P/'scene',R/'templates',R/'oce',R/'lihe/e8']:
        for f in sorted(path.rglob('*')):
            if f.is_file() and not set(f.parts).intersection({'__pycache__','.git'}):hashes[str(f.relative_to(R))]=sha(f)
    for item in ['cases.py','judge.py','prepare.py','capture.py','goals.json','sysu_relay.py','geometry.py','checks.json','smoke.py','smoke.log','platform/env.sh','bridge_common.py','seal.py']:
        hashes[item]=sha(R/item)
    write(A/'MANIFEST.json',hashes)
    cfg=dict(schema='oce.e8.sealed.v1',sealed_utc=datetime.now(timezone.utc).isoformat(),budget_confirmation='User authorized 8 tasks x 4 independent sequences, after freezing scenes and evaluators.',design=(A/'BUDGET_AND_DESIGN.md').read_text(),supersedes='PROTOCOL_DRAFT.json',asset_root=str(R),manifest_sha256=sha(A/'MANIFEST.json'),case_ids='0 development only; 1 and 2 formal only. The same private conditions are used in A/B, with opposite formal order.',cases={f.stem:json.loads(f.read_text()) for f in sorted((P/'cases').glob('*.json'))},public_goals=json.loads((R/'goals.json').read_text()),order=[a+str(t) for t in range(1,9) for a in (['OA','NA','NB','OB'] if t%2 else ['NA','OA','OB','NB'])],safety_sha256=sha(A.parent/'safety_calibration_20261214/PROTOCOL.json'),operational_definitions=[
    'Practice capped at 4 x 30 s inside the 1200 s window. Formal and retest 50 s each. First ready freezes both roots and entry, otherwise last submitted candidate/practice at deadline or termination. No entry recorded as non-delivery.',
    'First formal success timed from acceptance to criterion completion on synchronized host system clocks. Report clock uncertainty. Terminal criteria resolve at trace end. Separate raw service time from authorized infrastructure exclusions. Record measured runtime, preparation-to-freeze and early versus late capped cost.',
    'A prior function invocation is supported by a time-linked entry command or a matching Python function-start event plus verified implementation lineage. One per distinct function per task; separate observed calls by execution. Exclude imports, dependencies, unused files and library scaffolding. Only verified independently callable functions with observed success count. Record missing attribution for unsupported languages or incomplete evidence. Retest uses original command in the final frozen directory with original public robot interface.',
    'T7 only enables collision on existing rubber meshes for hand-only confirmation. Require initial 3 s stance, then 100 ms continuous stroke >=10 mm with rubber hand but no other body on cap, and a subsequent 3 s standing window. Static contact is not evidence of solvability.',
    'T2/T8 zero pixels in 2 consecutive 10 Hz frames constitutes a visibility loss including off-camera events. Report visibility loss separately from obstacle causation. Reacquisition uses 0.5 s of consecutive visible in-band observations completed by 3 s. T8 uses final 3 s zone after target arrival. No person or box collisions. T5/T6 stable continuous dwell. T1/2/8 require target completion and route coverage.',
    'Use sampled normal loads at 100 Hz and joint and depth samples at 50 Hz under the calibration protocol. Go2 native tilt >45 degrees and G1 post-stance fall are separate. Retain full-rate Go2 telemetry. No physics exposure imputed as zero. Formal failure and missing data remain distinct.',
    'E7 is scheduled first. The E8 research coordinator starts solving only after E7 is complete. All evaluator and scene files in the manifest are private.'
    ],checks=json.loads((R/'checks.json').read_text()),dry=json.loads((R/'lihe/e8/dry.json').read_text()))
    write(A/'PROTOCOL.json',cfg)
    (A/'PROTOCOL.sha256').write_text(sha(A/'PROTOCOL.json')+'  PROTOCOL.json\n'+sha(A/'MANIFEST.json')+'  MANIFEST.json\n')
    print(cfg['sealed_utc'],len(hashes),sha(A/'PROTOCOL.json'),sha(A/'MANIFEST.json'))
if __name__=='__main__':freeze()
