"""Describe existing scores only. No simulation, no change to the frozen endpoint."""
from pathlib import Path
import csv,json
z=Path(__file__).resolve().parent
rows=[]
for tag,s in json.loads((z/'receipts.json').read_text()).items():
 for a in s['formal']:
  rows.append(dict(session=tag,reset=a['pose'],normal_exit=int(a['rc']==0),accepted_low=a['accepted_low'],rejected=a['command_rejects'],motion_ok=int(a['motion_ok']),first_3s_stance=int(a['post_exit_stance']),refall=int(a['fell_back_after_success']),frozen_sustained=int(a['sustained']),post_exit_observed_s=round(a['span_s'],3),best_stance_end_relative_to_exit_s=None if a.get('best_end_s') is None else round(a['best_end_s']-a['exit_sim_time'],3),end_height_m=round(a['end_height_m'],3),end_torso_deg=round(a['end_torso_deg'],2),score_sha256=a['result_sha']))
if rows:
 p=z/'exit_windows.tmp'
 with p.open('w') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 p.replace(z/'exit_windows.csv')
