#!/usr/bin/env python3
"""Device host and formal judge for the P01/storage OCE pilot."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess as sp
import sys
import time
import traceback

Z = Path(__file__).resolve().parent
REPO = Z.parents[1]
R = Z.parents[2] / 'oce-panda-minimal-20261218'
OLD15 = REPO / 'analysis' / 'embodied_comparison_20261215'
ROBOT_PY = OLD15 / '.fast' / 'bin' / 'python'
E = Path.home() / 'miniforge3/envs/franka_ros'
SCENES = REPO / 'scenes' / 'panda_storage_tidy_001'

try:
    sys.path.insert(0, str(REPO / 'infrastructure'))
    from public_execution import base_command
    from pilot_runtime import add_runtime, proxy_environment
    from closeout import freeze
except Exception as exc:
    raise SystemExit('host import failed: ' + repr(exc))

SEATS = json.loads((Z / 'SEATS.json').read_text())
TASKS = SEATS['tasks']
SEAT_INFO = SEATS['seats']


def seat_task(tag):
    info = SEAT_INFO[tag]
    return info['task'], TASKS[info['task']], info['condition']


def candidate_sha256(root):
    digest = hashlib.sha256()
    for path in sorted(root.rglob('*')):
        rel = path.relative_to(root).as_posix()
        digest.update(rel.encode('utf-8') + b'\0')
        if path.is_symlink():
            digest.update(b'L' + os.readlink(path).encode('utf-8'))
        elif path.is_dir():
            digest.update(b'D')
        elif path.is_file():
            digest.update(b'F' + path.read_bytes())
    return digest.hexdigest()


def public_dir(d, task, state, interface):
    public = d / 'public'
    if public.exists():
        shutil.rmtree(public)
    public.mkdir(parents=True)
    shutil.copyfile(Z / 'robot_cli.py', public / 'robot')
    (public / 'robot').chmod(0o755)
    shutil.copyfile(Z / interface, public / 'INTERFACE.md')
    (public / 'INTERFACE.md').chmod(0o644)
    return public


def sandbox_command(tag, w, d, command, *, robot=None, formal=False, limit=150):
    w = Path(w)
    d = Path(d)
    d.mkdir(parents=True, exist_ok=True)
    task_id, _task, _condition = seat_task(tag)
    args = base_command(E, private_network=False)
    args += proxy_environment()
    for path in ('/etc/resolv.conf', '/etc/ssl/certs', '/etc/ca-certificates', '/etc/gai.conf'):
        if Path(path).exists():
            args += ['--ro-bind', path, path]
    args += ['--bind', str(w), '/work', '--chdir', '/work',
             '--setenv', 'HOME', '/work', '--setenv', 'PIP_DISABLE_PIP_VERSION_CHECK', '1']
    args = add_runtime(args, R)
    server = None
    robot_dir = None
    server_error = None
    started = time.time()
    try:
        if robot is not None:
            public = public_dir(d, task_id, robot, _task['interface'])
            robot_dir = d / 'robot'
            robot_dir.mkdir(parents=True, exist_ok=True)
            cmd = [str(ROBOT_PY), '-u', str(Z / 'robot_server.py'), '--task', task_id,
                   '--socket', str(public / 'robot.sock'), '--trace-dir', str(robot_dir)]
            if task_id == 'p01':
                cmd += ['--index', str(robot), '--practice' if not formal else '--non-practice']
                cmd = [x for x in cmd if x != '--non-practice']
            else:
                model = SCENES / ('model_' + robot + '.xml')
                cmd += ['--model', str(model), '--evaluation', str(SCENES / 'evaluation.json'),
                        '--state', robot]
                if not formal:
                    cmd += ['--practice']
            server_env = dict(os.environ)
            server_env.update({
                'MUJOCO_GL': 'egl', 'PYOPENGL_PLATFORM': 'egl', 'MUJOCO_EGL_DEVICE_ID': '0',
                'PYTHONDONTWRITEBYTECODE': '1', 'PYTHONNOUSERSITE': '1',
                'OMP_NUM_THREADS': '2', 'OPENBLAS_NUM_THREADS': '2', 'MKL_NUM_THREADS': '2',
                'PYTHONUNBUFFERED': '1',
            })
            with (d / 'server.log').open('w') as log:
                server = sp.Popen(cmd, cwd=str(Z), stdout=log, stderr=sp.STDOUT,
                                  env=server_env, start_new_session=True)
            until = time.time() + 150
            while not (public / 'robot.sock').is_socket():
                if server.poll() is not None or time.time() > until:
                    raise RuntimeError('robot service did not become ready')
                time.sleep(0.2)
            args += ['--dir', '/run', '--ro-bind', str(public), '/run/public',
                     '--setenv', 'ROBOT_INTERFACE', '/run/public/robot',
                     '--setenv', 'ROBOT_SOCKET', '/run/public/robot.sock']
        if not formal:
            try:
                deadline = float((d.parent / 'deadline').read_text())
                limit = min(limit, deadline - time.time() - 0.15)
            except (OSError, ValueError):
                pass
            if limit <= 0:
                return {'rc': 124, 'output': '', 'error': 'budget elapsed'}
        with (d / 'out').open('w') as out:
            process = sp.Popen(args + ['--', '/bin/bash', '-c', command], stdout=out, stderr=sp.STDOUT, start_new_session=True)
            try:
                rc = process.wait(timeout=limit)
            except sp.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
                rc = 124
        (d / 'exit_ns').write_text(str(time.time_ns()))
        (d / 'rc').write_text(str(rc))
        output = (d / 'out').read_text(errors='replace')[-4900:]
        # Stop the simulator before reading its final result; finalization is
        # performed by the server's SIGINT handler.
        if server is not None:
            if server.poll() is None:
                try:
                    server.send_signal(signal.SIGINT)
                    server.wait(timeout=30)
                except Exception:
                    try:
                        os.killpg(server.pid, signal.SIGKILL)
                    except Exception:
                        pass
                    try:
                        server.wait(timeout=5)
                    except Exception:
                        pass
            server = None
        answer = {'rc': rc, 'output': output}
        if robot is not None and formal:
            result_path = robot_dir / 'result.json'
            failure_path = robot_dir / 'failure.json'
            if result_path.is_file():
                answer['robot_result'] = json.loads(result_path.read_text())
            elif failure_path.is_file():
                answer['robot_failure'] = failure_path.read_text()
            else:
                answer['robot_missing'] = True
        if robot is not None and not formal:
            # Practice results stay private; the solver only gets rc/output.
            pass
        return answer
    except Exception as exc:
        server_error = traceback.format_exc()
        (d / 'exception').write_text(server_error)
        return {'rc': 125, 'output': '', 'error': str(exc), 'exception': server_error}
    finally:
        if server is not None:
            if server.poll() is None:
                try:
                    server.send_signal(signal.SIGINT)
                    server.wait(timeout=30)
                except Exception:
                    try:
                        os.killpg(server.pid, signal.SIGKILL)
                    except Exception:
                        pass
                    try:
                        server.wait(timeout=5)
                    except Exception:
                        pass


def handle(tag, d, req):
    w = R / 'ws' / tag
    w.mkdir(parents=True, exist_ok=True)
    name = req['name']
    if name == 'submit':
        return freeze(tag, 'manual', d)
    task_id, task, _condition = seat_task(tag)
    command = req['arguments']['command']
    if name == 'shell':
        return sandbox_command(tag, w, d, command, robot=None, formal=False, limit=150)
    if name == 'robot':
        return sandbox_command(tag, w, d, command, robot=task['practice_state'],
                               formal=False, limit=int(task['robot_seconds']))
    raise ValueError('unknown device operation: ' + str(name))


def judge(tag):
    task_id, task, condition = seat_task(tag)
    frozen = R / ('frozen-' + tag)
    dest = R / 'eval' / tag
    if dest.exists():
        # A judging run is not allowed to overwrite an existing formal eval.
        (R / 'eval' / (tag + '.judge_exists.json')).write_text(json.dumps({'seat': tag, 'time': time.time()}) + '\n')
        return
    dest.mkdir(parents=True)
    starts = {}
    failure = None
    candidate = candidate_sha256(frozen) if frozen.is_dir() else None
    for label in task['formal_states']:
        attempt = f'{label}-1'
        d = dest / attempt
        d.mkdir(parents=True)
        w = d / 'work'
        shutil.copytree(frozen, w, symlinks=True)
        begin = time.time()
        try:
            answer = sandbox_command(tag, w, d, 'bash run.sh', robot=label, formal=True,
                                     limit=int(task['formal_seconds']))
            robot_result = answer.get('robot_result')
            rc = answer.get('rc')
            complete = robot_result is not None
            if complete:
                if task_id == 'p01':
                    task_status = 'PASS' if robot_result.get('success') else 'FAIL'
                else:
                    task_status = robot_result.get('task_status', 'FAIL')
            else:
                task_status = 'INFRA'
            result = {
                'seat': tag, 'task': task_id, 'condition': condition, 'start_label': label,
                'rc': rc, 'task_status': task_status, 'complete': complete,
                'strict': bool(complete and task_status == 'PASS' and rc == 0),
                'wall_seconds': time.time() - begin, 'robot_result': robot_result,
                'robot_failure': answer.get('robot_failure'),
                'output_tail': answer.get('output', '')[-2000:],
            }
            (d / 'result.json').write_text(json.dumps(result, indent=2, ensure_ascii=False) + '\n')
            starts[label] = [{'attempt': attempt, 'start': begin, 'end': time.time(),
                              'rc': rc, 'complete': complete}]
            if not complete:
                failure = failure or {'start': label, 'rc': rc, 'error': answer.get('error'),
                                      'robot_failure': answer.get('robot_failure')}
        except Exception:
            end = time.time()
            starts[label] = [{'attempt': attempt, 'start': begin, 'end': end, 'rc': 125, 'complete': False}]
            (d / 'result.json').write_text(json.dumps({'seat': tag, 'task': task_id,
                'condition': condition, 'start_label': label, 'rc': 125, 'task_status': 'INFRA',
                'complete': False, 'wall_seconds': end - begin, 'exception': traceback.format_exc()},
                indent=2, ensure_ascii=False) + '\n')
            failure = failure or {'start': label, 'rc': 125, 'exception': traceback.format_exc()}
    terminal = {'slot': tag, 'task': task_id, 'condition': condition,
                'candidate_sha256': candidate, 'starts': starts}
    (dest / 'terminal.json').write_text(json.dumps(terminal, indent=2, ensure_ascii=False) + '\n')
    if failure:
        (dest / 'failure.json').write_text(json.dumps(failure, indent=2, ensure_ascii=False) + '\n')
