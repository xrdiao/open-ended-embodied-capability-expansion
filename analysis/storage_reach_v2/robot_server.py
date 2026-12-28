#!/usr/bin/env python3
"""Private evaluator-side Franka robot service for the P01/storage OCE pilot.

One process serves one fresh episode over a Unix socket.  The public client
(/run/public/robot) only sees observations and the same 7-D normalized action
contract.  The success predicate and the private evaluator stay here.
"""
import argparse
import base64
import hashlib
import io
import json
import os
from pathlib import Path
import signal
import socket
import sys
import traceback

import numpy as np

ROOT = Path(__file__).resolve().parent
REPO = ROOT.parents[1]
CORE8 = REPO / 'analysis' / 'embodied_comparison_20261216' / 'core8'
OLD15 = REPO / 'analysis' / 'embodied_comparison_20261215'


def png64(frame):
    from PIL import Image
    buffer = io.BytesIO()
    Image.fromarray(np.asarray(frame, dtype=np.uint8)).save(buffer, format='PNG')
    return base64.b64encode(buffer.getvalue()).decode('ascii')


def rgb_sha(frame):
    return hashlib.sha256(np.ascontiguousarray(np.asarray(frame, dtype=np.uint8)).tobytes()).hexdigest()


class P01Robot:
    task = 'p01'

    def __init__(self, index, trace_dir, practice=False):
        self.trace_dir = Path(trace_dir)
        self.trace_dir.mkdir(parents=True, exist_ok=True)
        os.environ.setdefault('LIBERO_CONFIG_PATH', str(self.trace_dir / 'libero-config'))
        os.environ.setdefault('XDG_CACHE_HOME', str(self.trace_dir / 'cache'))
        os.environ.setdefault('NUMBA_CACHE_DIR', str(self.trace_dir / 'numba'))
        sys.path.insert(0, str(OLD15))
        sys.path.insert(0, str(OLD15 / 'vendor' / 'hf-libero'))
        from scene import Scene
        import random
        self.index = int(index)
        self.seed = 20261215 + self.index
        self.practice = bool(practice)
        random.seed(self.seed)
        np.random.seed(self.seed)
        try:
            import torch
            torch.manual_seed(self.seed)
        except Exception:
            pass
        self.scene = Scene('libero_spatial', 0, self.index, self.seed)
        self.frozen = json.loads((CORE8 / 'panda-freeze' / f'libero_spatial-0-{self.index}' / 'result.json').read_text())
        self.verify_initial()
        self.trace_dir = Path(trace_dir)
        self.trace_dir.mkdir(parents=True, exist_ok=True)
        self.trace = (self.trace_dir / 'trace.jsonl').open('w', buffering=1)

    def verify_initial(self):
        f = self.frozen
        assert self.scene.budget == int(f['physical_budget']) == 220, 'P01 budget mismatch'
        assert self.scene.language == f['language'], 'P01 language mismatch'
        assert self.scene.init_file_state_sha256 == f['init_file_state_sha256'], 'P01 init file mismatch'
        assert self.scene.fixed_state_sha256 == f['fixed_state_sha256'], 'P01 fixed state mismatch'
        assert self.scene.start_state_sha256 == f['start_state_sha256'], 'P01 start state mismatch'
        assert np.allclose(np.asarray(self.scene.state(), dtype=float), np.asarray(f['initial_robot_state'], dtype=float), atol=1e-7), 'P01 robot state mismatch'
        images = self.scene.images()
        for camera, expected in f['initial_images'].items():
            assert rgb_sha(images[camera]) == expected['rgb_sha256'], 'P01 initial image mismatch: ' + camera
        assert not self.scene.success, 'P01 initial predicate already true'

    def observation(self):
        frames = self.scene.images()
        return {
            'state': [float(x) for x in self.scene.state()],
            'images': {name: png64(frame) for name, frame in frames.items()},
            'remaining_control_steps': int(self.scene.budget - self.scene.steps),
            'episode_closed': bool(self.scene.success or self.scene.steps >= self.scene.budget),
            'rejected_actions': 0,
        }

    def step(self, actions):
        if self.scene.success or self.scene.steps >= self.scene.budget:
            raise ValueError('episode is closed')
        actions = np.asarray(actions, dtype=float)
        if actions.ndim != 2 or actions.shape[1] != 7 or not len(actions):
            raise ValueError('expected one or more seven-component actions')
        if len(actions) > self.scene.budget - self.scene.steps:
            raise ValueError('action list exceeds remaining control steps')
        if not np.isfinite(actions).all() or np.max(np.abs(actions)) > 1:
            raise ValueError('actions must be finite numbers within [-1,1]')
        self.trace.write(json.dumps({'event': 'actions', 'start_step': self.scene.steps, 'actions': actions.tolist()}) + '\n')
        for action in actions:
            if self.scene.success or self.scene.steps >= self.scene.budget:
                break
            self.scene.step(action)
        self.trace.write(json.dumps({'event': 'state', 'step': self.scene.steps, 'state': [float(x) for x in self.scene.state()],
                                     'success_predicate': bool(self.scene.success)}) + '\n')
        return self.observation()

    def finalize(self, request):
        result = {
            'task': self.task, 'init_index': self.index, 'seed': self.seed, 'practice': self.practice,
            'success': bool(self.scene.success), 'task_status': 'PASS' if self.scene.success else 'FAIL',
            'physical_steps': int(self.scene.steps), 'physical_budget': int(self.scene.budget),
            'start_state_sha256': self.scene.start_state_sha256,
            'init_file_state_sha256': self.scene.init_file_state_sha256,
            'fixed_state_sha256': self.scene.fixed_state_sha256,
            'language': self.scene.language, 'request': request,
            'evaluator': 'libreo_spatial_0_original_success',
        }
        self.trace.write(json.dumps({'event': 'result', 'result': result}, ensure_ascii=False) + '\n')
        self.trace.close()
        self.scene.close()
        return result

    def close(self):
        try:
            self.trace.close()
        except Exception:
            pass
        try:
            self.scene.close()
        except Exception:
            pass


class StorageRobot:
    task = 'storage'

    def __init__(self, model, evaluation, state, trace_dir, practice=False, budget=36000):
        sys.path.insert(0, str(ROOT))
        from storage_env import StorageEnv
        self.model = Path(model).resolve()
        self.evaluation = Path(evaluation).resolve()
        self.state = state
        self.practice = bool(practice)
        self.trace_dir = Path(trace_dir)
        self.trace_dir.mkdir(parents=True, exist_ok=True)
        manifest_path = self.model.parent / 'INITIAL_STATES.json'
        manifest = json.loads(manifest_path.read_text())
        entry = manifest['states'][state]
        actual = hashlib.sha256(self.model.read_bytes()).hexdigest()
        assert actual == entry['model_sha256'], 'storage model hash mismatch'
        self.model_sha256 = actual
        self.env = StorageEnv(self.model, self.evaluation, self.trace_dir, budget=budget,
                              success_interval_s=1e9)
        # The robot's public episode ends at the task budget; OCE does not expose
        # the private success predicate to the solver.
        self.trace = (self.trace_dir / 'trace.jsonl').open('w', buffering=1)
        self.trace.write(json.dumps({'event': 'initial', 'state': state, 'model_sha256': actual,
                                     'language': self.env.language, 'budget': budget}) + '\n')

    def observation(self):
        self.env._refresh_images_and_raw()
        return {
            'state': [float(x) for x in self.env.state()],
            'images': {name: png64(frame) for name, frame in self.env.images().items()},
            'remaining_control_steps': int(self.env.budget - self.env.steps),
            'episode_closed': bool(self.env.steps >= self.env.budget),
            'rejected_actions': int(self.env.rejected_actions),
        }

    def step(self, actions):
        if self.env.steps >= self.env.budget:
            raise ValueError('episode is closed')
        actions = np.asarray(actions, dtype=float)
        if actions.ndim != 2 or actions.shape[1] != 7 or not len(actions):
            raise ValueError('expected one or more seven-component actions')
        if len(actions) > self.env.budget - self.env.steps:
            raise ValueError('action list exceeds remaining control steps')
        if not np.isfinite(actions).all() or np.max(np.abs(actions)) > 1:
            raise ValueError('actions must be finite numbers within [-1,1]')
        self.trace.write(json.dumps({'event': 'actions', 'start_step': self.env.steps, 'actions': actions.tolist()}) + '\n')
        for action in actions:
            if self.env.steps >= self.env.budget:
                break
            self.env.step(action, render=False)
        self.trace.write(json.dumps({'event': 'state', 'step': self.env.steps,
                                     'state': [float(x) for x in self.env.state()],
                                     'rejected_actions': int(self.env.rejected_actions)}) + '\n')
        return self.observation()

    def finalize(self, request):
        result = self.env.finalize()
        out = {
            'task': self.task, 'state': self.state, 'practice': self.practice,
            'success': bool(result.get('task_status') == 'PASS'),
            'task_status': result.get('task_status'),
            'control_steps': int(self.env.steps), 'sim_seconds': float(self.env.d.time),
            'model_sha256': self.model_sha256, 'request': request,
            'evaluator': 'sysu_storage_review_current',
        }
        self.trace.write(json.dumps({'event': 'result', 'result': out}, ensure_ascii=False) + '\n')
        self.trace.close()
        return out

    def close(self):
        try:
            self.trace.close()
        except Exception:
            pass
        try:
            self.env.close()
        except Exception:
            pass


class Server:
    def __init__(self, robot, socket_path, trace_dir):
        self.robot = robot
        self.socket_path = Path(socket_path)
        self.trace_dir = Path(trace_dir)
        self.finalized = False
        self.stop = False
        self.request = 'unknown'

    def handle(self, request):
        if not isinstance(request, dict):
            raise ValueError('request must be a JSON object')
        operation = request.get('operation')
        self.request = str(request.get('request', 'unknown'))
        if operation == 'observe':
            return self.robot.observation()
        if operation == 'step':
            return self.robot.step(request.get('actions'))
        raise ValueError('unknown operation')

    def serve(self):
        self.socket_path.parent.mkdir(parents=True, exist_ok=True)
        try:
            self.socket_path.unlink()
        except FileNotFoundError:
            pass
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.bind(str(self.socket_path))
        os.chmod(self.socket_path, 0o600)
        sock.listen(8)
        sock.settimeout(0.5)
        signal.signal(signal.SIGTERM, lambda *_: setattr(self, 'stop', True))
        signal.signal(signal.SIGINT, lambda *_: setattr(self, 'stop', True))
        while not self.stop:
            try:
                connection, _ = sock.accept()
            except socket.timeout:
                continue
            with connection:
                stream = connection.makefile('rwb')
                line = stream.readline(1 << 20)
                if not line:
                    continue
                try:
                    request = json.loads(line)
                    data = self.handle(request)
                    reply = {'ok': True, 'data': data}
                except Exception as error:
                    reply = {'ok': False, 'error': str(error)}
                stream.write((json.dumps(reply, ensure_ascii=False) + '\n').encode())
                stream.flush()
        sock.close()
        self.finish()

    def finish(self):
        if self.finalized:
            return
        self.finalized = True
        try:
            result = self.robot.finalize(self.request)
            (self.trace_dir / 'result.json').write_text(json.dumps(result, indent=2, ensure_ascii=False) + '\n')
        except Exception:
            (self.trace_dir / 'failure.json').write_text(traceback.format_exc())
            raise


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--task', choices=('p01', 'storage'), required=True)
    parser.add_argument('--socket', required=True)
    parser.add_argument('--trace-dir', required=True)
    parser.add_argument('--index', type=int)
    parser.add_argument('--model')
    parser.add_argument('--evaluation')
    parser.add_argument('--state')
    parser.add_argument('--practice', action='store_true')
    args = parser.parse_args()
    if args.task == 'p01':
        robot = P01Robot(args.index, args.trace_dir, practice=args.practice)
    else:
        robot = StorageRobot(args.model, args.evaluation, args.state, args.trace_dir,
                             practice=args.practice)
    server = Server(robot, args.socket, args.trace_dir)
    try:
        server.serve()
    finally:
        robot.close()


if __name__ == '__main__':
    main()
