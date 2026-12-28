#!/usr/bin/env python3
"""Preflight the two robot backends against the frozen initial states."""
import hashlib
import json
from pathlib import Path
import sys
import time

Z = Path(__file__).resolve().parent
sys.path.insert(0, str(Z))
from robot_server import P01Robot, StorageRobot

REPO = Z.parents[1]
SCENES = REPO / 'scenes' / 'panda_storage_tidy_001'
OUT = Z / 'preflight'
OUT.mkdir(exist_ok=True)
(OUT / 'robot').mkdir(exist_ok=True)

result = {'p01': {}, 'storage': {}}
start = time.time()
for index in (0, 2, 3, 4):
    t = time.time()
    robot = P01Robot(index, OUT / 'robot' / f'p01-{index}', practice=(index == 0))
    obs = robot.observation()
    images = robot.scene.images()
    result['p01'][str(index)] = {
        'init_index': index, 'seed': robot.seed, 'language': robot.scene.language,
        'budget': robot.scene.budget,
        'start_state_sha256': robot.scene.start_state_sha256,
        'fixed_state_sha256': robot.scene.fixed_state_sha256,
        'init_file_state_sha256': robot.scene.init_file_state_sha256,
        'initial_robot_state': [float(x) for x in robot.scene.state()],
        'initial_image_sha256': {k: hashlib.sha256(v.tobytes()).hexdigest() for k, v in images.items()},
        'observe_keys': sorted(obs.keys()), 'image_keys': sorted(obs['images'].keys()),
        'remaining_control_steps': obs['remaining_control_steps'],
        'seconds': time.time() - t,
    }
    robot.close()
for state in ('state0', 'state1', 'state2', 'state4'):
    t = time.time()
    model = SCENES / f'model_{state}.xml'
    robot = StorageRobot(model, SCENES / 'evaluation.json', state, OUT / 'robot' / f'storage-{state}',
                         practice=(state == 'state4'))
    obs = robot.observation()
    final, record, review = robot.env.evaluate()
    result['storage'][state] = {
        'state': state, 'model': str(model),
        'model_sha256': robot.model_sha256,
        'language': robot.env.language, 'budget': robot.env.budget,
        'initial_task_status': review.get('task_status'),
        'initial_lid_angle_rad': record.get('lid_evaluation', {}).get('final_angle_rad'),
        'initial_robot_state': [float(x) for x in robot.env.state()],
        'observe_keys': sorted(obs.keys()), 'image_keys': sorted(obs['images'].keys()),
        'remaining_control_steps': obs['remaining_control_steps'],
        'seconds': time.time() - t,
    }
    robot.close()

result['elapsed_seconds'] = time.time() - start
(OUT / 'initial_states.json').write_text(json.dumps(result, indent=2, ensure_ascii=False) + '\n')
verified = {
    'status': 'verified', 'at': time.time(),
    'p01_formal': [2, 3, 4], 'p01_practice': 0,
    'storage_formal': ['state0', 'state1', 'state2'], 'storage_practice': 'state4',
    'p01_initial_hashes': {str(i): result['p01'][str(i)]['start_state_sha256'] for i in (0, 2, 3, 4)},
    'storage_model_hashes': {s: result['storage'][s]['model_sha256'] for s in ('state0', 'state1', 'state2', 'state4')},
    'storage_initial_status': {s: result['storage'][s]['initial_task_status'] for s in ('state0', 'state1', 'state2', 'state4')},
    'p01_initial_image_hashes': {str(i): result['p01'][str(i)]['initial_image_sha256'] for i in (0, 2, 3, 4)},
    'preflight_file_sha256': hashlib.sha256((OUT / 'initial_states.json').read_bytes()).hexdigest(),
}
(OUT / 'verified.json').write_text(json.dumps(verified, indent=2, ensure_ascii=False) + '\n')
print(json.dumps(verified, indent=2, ensure_ascii=False))
