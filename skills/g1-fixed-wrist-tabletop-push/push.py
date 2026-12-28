"""Tabletop pushing with a fixed wrist, public FK, and RGB-D verification."""
from concurrent.futures import ThreadPoolExecutor
import json
import time
import numpy as np
from scipy.spatial.transform import Rotation
from tabletop import tabletop, write_record
from guarded_wrist import GuardedWrist


def smooth(t):
    s = np.clip(t, 0., 1.)
    return s*s*(3.-2.*s)


def connect_joints(start, goal, limits, clear, sign):
    """Find a collision-checked ingress by growing two joint-space trees."""
    rng = np.random.default_rng(17)
    trees = [([start.copy()],[-1]), ([goal.copy()],[-1])]
    lower, upper = limits
    step = .44

    def extend(tree, target):
        nodes, parents = tree
        arr = np.asarray(nodes)
        i = int(np.argmin(np.sum((arr-target)**2,axis=1)))
        start_point = nodes[i]
        delta = target-start_point
        size = np.linalg.norm(delta)
        if size < 1e-7:
            return i, True
        point = start_point+delta*min(step/size,1.)
        if not clear(start_point,point,5):
            return None, False
        nodes.append(point)
        parents.append(i)
        return len(nodes)-1, size <= step

    for k in range(950):
        a, b = k%2, 1-k%2
        if k % 10 == 0:
            target = trees[b][0][0]
        elif k % 4:
            f = rng.uniform()
            bias = rng.normal(0.,.72,size=7)
            bias[1] += sign*.45
            bias[0] += .22
            target = np.clip((1-f)*start+f*goal+bias,lower,upper)
        else:
            target = rng.uniform(lower,upper)
        i, _ = extend(trees[a],target)
        if i is None:
            continue
        target = trees[a][0][i]
        for _ in range(20):
            j, reached = extend(trees[b],target)
            if j is None or reached:
                break
        if not reached:
            continue
        indices = (i,j) if a == 0 else (j,i)
        paths = []
        for (nodes,parents), idx in zip(trees,indices):
            path = []
            while idx >= 0:
                path.append(nodes[idx])
                idx = parents[idx]
            paths.append(path)
        path = paths[0][::-1]+paths[1][1:]
        smoothed = [path[0]]
        i = 0
        while i < len(path)-1:
            j = next(j for j in range(len(path)-1,i,-1) if clear(path[i],path[j],24))
            smoothed.append(path[j])
            i = j
        return smoothed
    return None


def joint_path(wrist, q, p, R, pre, end, orient):
    """Plan a straight sweep and a collision-checked joint-space ingress."""
    arm = wrist.ids
    n = max(3, int(np.linalg.norm(end-pre)/.013)+1)
    points = np.linspace(pre, end, n)
    def candidate_sequence(points, seed):
        result = []
        for point in points:
            target, error, clear = wrist.solve(q,p,R,point,orient,seed,search=True)
            if error > .015 or clear < -.004:
                print("ik rejected",point.round(3),round(error,4),round(clear,4),flush=True)
                return None
            result.append(target)
            seed = target
        return result

    def clear_segment(a, b, samples=20):
        trial = q.copy()
        for f in np.linspace(0,1,samples):
            trial[arm] = (1-f)*a+f*b
            if wrist.clearance(trial,p,R) < -.004:
                return False
        return True

    approach_seed = np.array([-.25, wrist.sign*.84, -wrist.sign*.66, -1.04,
                              -wrist.sign*.85, .43, wrist.sign*1.25])
    result = candidate_sequence(points, approach_seed)
    if result is None:
        reverse = candidate_sequence(points[::-1], approach_seed)
        result = reverse[::-1] if reverse is not None else None
    if result is None:
        return None
    if not all(clear_segment(a,b) for a,b in zip(result,result[1:])):
        print('between IK samples rejected',flush=True)
        return None
    ready = result[0]
    if clear_segment(q[arm],ready):
        ingress = [q[arm],ready]
    else:
        outward = [np.array([-.15, wrist.sign*.95, 0., .1, 0., 0., 0.]),
                   np.array([-.75, wrist.sign*.65, 0., .9, 0., 0., 0.]),
                   np.array([.05, wrist.sign*1.1, -wrist.sign*.35, -.65, 0., .2, 0.])]
        ingress = next(([q[arm],mid,ready] for mid in outward
                        if clear_segment(q[arm],mid) and clear_segment(mid,ready)),None)
        if ingress is None:
            ingress = connect_joints(q[arm],ready,wrist.bounds,clear_segment,wrist.sign)
        if ingress is None:
            print("ingress rejected",q[arm].round(3),ready.round(3),flush=True)
            return None
    return points, np.asarray(result), np.asarray(ingress)


def path_sample(samples, phase):
    step = np.clip(phase,0,1)*(len(samples)-1)
    i = min(int(step),len(samples)-2)
    fraction = step-i
    return (1-fraction)*samples[i]+fraction*samples[i+1]


def scene(sensors):
    frame = sensors.frame()
    if frame is None:
        return None, {}
    return frame, tabletop(frame)


def push_mission(control, folder, args):
    first = control.wait_frame()
    initial = tabletop(first)
    write_record(folder, 'initial', first, initial)
    required = ('red','blue','table_bounds')
    if args.survey_approach:
        deadline = time.monotonic()+20
        def scan(t,q,R,odom):
            pitch = -.54*smooth((t-.7)/1.7)
            return [0.,0.,0.],control.init,.77,(0.,pitch,0.)
        while control.tick < 3500 and time.monotonic() < deadline:
            control.step(scan)
        first = control.s.frame()
        initial = tabletop(first)
        write_record(folder,'raised-view',first,initial)
    print('initial', initial, flush=True)
    if not all(n in initial for n in required):
        raise RuntimeError('red block, blue patch or desk edge missing from current RGB-D')
    edge = initial['table_bounds'][0, 0]
    cutoff = edge - args.standoff
    side = 'right' if initial['red'][1] < 0 else 'left'
    reference = initial
    last_view = -100
    last_lidar = -1
    obstacles = None
    scan_done = control.tick/1000.
    guard_limit = None
    back_cutoff = None
    wrist = None
    arm = np.arange(15,22) if side == "left" else np.arange(22,29)
    y_goal = np.clip((initial['red'][1] + initial['blue'][1])/2 +
                     (.125 if side == 'right' else -.125), -.28, .28)
    height = .77 + args.lower
    pitch = args.pitch
    phase = 'walk'
    since = 0.
    upper = control.init.copy()
    finished = False
    attempt = 0
    push = None
    saved_blue = None
    verified = []
    success = False
    pool = ThreadPoolExecutor(max_workers=1)
    future = None

    def enter(name, t):
        nonlocal phase, since
        phase, since = name, t
        print(f' phase={phase} t={t:.2f}', flush=True)

    def choose(t, q, R, odom):
        nonlocal wrist, upper, finished, push, saved_blue, cutoff, edge
        nonlocal reference, last_view, last_lidar, obstacles, guard_limit
        nonlocal attempt, verified, success, future, back_cutoff
        _, p, _, v = odom
        yaw = R.as_euler('xyz')[2]
        if phase == 'walk':
            vel = np.zeros(3)
            distance = cutoff-p[0]
            if args.survey_approach and t*1000-last_view >= 280 and .40 < distance < 1.15:
                frame, observed = scene(control.s)
                if all(n in observed for n in required):
                    full_top = np.min(np.diff(observed['red_bounds'],axis=0)) > .049
                    full_blue = np.min(np.diff(observed['blue_bounds'],axis=0)) > .15
                    if full_top and full_blue and not observed['red_clipped'] and .047 < observed['red'][2]-observed['table'] < .12:
                        if np.linalg.norm(observed['blue']-reference['blue']) < .22:
                            reference = observed
                            edge = min(observed['table_bounds'][0,0],observed['red_bounds'][0,0]-.015)
                            cutoff = edge-args.standoff
                            distance = cutoff-p[0]
                    last_view = t*1000
            max_walk = 15 if args.survey_approach else 6
            if t > max(.8,scan_done) and distance > 0 and t < scan_done+max_walk:
                vx = .30 if args.survey_approach and distance>.48 else .24
                vel = np.array([vx, np.clip(1.2*(y_goal-p[1]), -.19, .19), np.clip(-2*yaw, -.35, .35)])
                if args.survey_approach:
                    radar = args.radar.lidar()
                    if radar is not None and radar[0] != last_lidar:
                        last_lidar,msg,tr,base = radar
                        dtype = '>f4' if msg.is_bigendian else '<f4'
                        xyz = np.ndarray((msg.height,msg.width,3),dtype,msg.data,
                                         strides=(msg.row_step,msg.point_step,4)).reshape(-1,3)
                        xyz = tr.apply(xyz[np.isfinite(xyz).all(axis=1)])
                        obstacles = xyz[(xyz[:,2]>.10)&(xyz[:,2]<1.51)]
                    if obstacles is None or t-last_lidar > .5:
                        raise RuntimeError('front corridor LiDAR feedback stale')
                    dx = obstacles[:,0]-p[0]
                    lateral = np.clip((y_goal-p[1])*dx, -.07, .07)
                    risky = ((dx>.19)&(dx<min(.52,distance+.10))&
                             (abs(obstacles[:,1]-p[1]-lateral)<.235)&(obstacles[:,0]<edge-.045))
                    if risky.any():
                        guard_limit = float(dx[risky].min())
                        raise RuntimeError(f'front corridor blocked {guard_limit:.2f} m before stance')
            elif t > max(.8,scan_done):
                if distance > .13:
                    raise RuntimeError('walk time limit before reaching desk')
                enter('settle', t)
            return vel, upper, .77, (0., 0., 0.)
        if phase == 'settle':
            blend = smooth((t-since-.85)/1.55)
            if t-since < 3.0:
                return [0.,0.,0.], upper, .77+blend*args.lower, (0.,blend*pitch,0.)
            enter('acquire', t)
        if phase == 'acquire':
            frame, observed = scene(control.s)
            if all(n in observed for n in ('red','blue','table')):
                attempt += 1
                write_record(folder, f'pre-{attempt}', frame, observed)
                saved_blue = observed['blue_bounds'].copy()
                red, blue, desk = observed['red'].copy(), observed['blue'], observed['table']
                if args.survey_approach and reference is not initial:
                    shift = observed['blue_bounds'][1] - reference['blue_bounds'][1]
                    blue = reference['blue'] + shift
                    if red[2]-desk < .065 or np.min(np.diff(observed['red_bounds'],axis=0)) < .049 or observed['red_clipped']:
                        red[:2] = reference['red'][:2] + shift
                        red[2] = desk + reference['red'][2] - reference['table']
                    print(' full-view reference',reference['tick'],reference['red'].round(3),reference['blue'].round(3),flush=True)
                elif red[2]-desk < .055:
                    red[:2] = blue + reference['red'][:2] - reference['blue']
                    red[2] = desk + reference['red'][2] - reference['table']
                direction = blue-red[:2]
                distance = np.linalg.norm(direction)
                if distance < .025:
                    enter('verify', t)
                    return np.zeros(3), upper, height, (0.,pitch,0.)
                direction /= distance
                edge_here = edge + blue[0] - reference['blue'][0]
                side_span = reference['table_bounds'][:,1] + blue[1] - reference['blue'][1]
                wrist = GuardedWrist(control.b, side, desk, edge_here, side_span)
                orientation = Rotation.from_euler('zyx', [yaw, .32, 0])
                surface = orientation.apply(wrist.surface)
                near_face = surface[:, :2] @ direction
                tip = surface[near_face > near_face.max()-.008].mean(axis=0)
                half = np.maximum((observed['red_bounds'][1]-observed['red_bounds'][0])/2, .033)
                radius = np.abs(direction) @ half
                z = desk + args.wrist_height
                p0 = np.r_[red[:2]-tip[:2]-direction*(radius+.026), z]
                # Keep the entire footprint inside the reconstructed region if reach allows.
                p1 = np.r_[blue-tip[:2]-direction*(radius-.004), z]
                def make_plan():
                    for delta, frac in ((0.,1.), (.011,1.), (0.,.88), (.011,.88), (.011,.77)):
                        end = p0+frac*(p1-p0)
                        lift = np.array([0.,0.,delta])
                        plan = joint_path(wrist,q,p,R,p0+lift,end+lift,orientation)
                        if plan is not None:
                            return *plan, orientation
                    return None
                print(f' plan {wrist.side} red={red.round(3)} blue={blue.round(3)} '
                      f'base={p.round(3)} wrist={p0.round(3)} -> {p1.round(3)}', flush=True)
                future = pool.submit(make_plan)
                enter('plan',t)
            elif t-since > 2:
                raise RuntimeError('could not reacquire block and blue region after stance')
        if phase == 'plan' and future.done():
            push = future.result()
            if push is None:
                raise RuntimeError('no collision-checked approach and tabletop sweep')
            print(' guarded sweep endpoints', push[0][[0,-1]].round(3), flush=True)
            enter('approach',t)
        if phase in ('approach','push','withdraw'):
            points, arms, ingress, orientation = push
            elapsed = t-since
            desired = None
            if phase == 'approach':
                leg = 1.15
                k = min(int(elapsed/leg),len(ingress)-2)
                blend = smooth((elapsed-k*leg)/leg)
                target = (1-blend)*ingress[k]+blend*ingress[k+1]
                if elapsed > leg*(len(ingress)-1)+.3:
                    enter('push',t)
            elif phase == 'push':
                travel = max(np.linalg.norm(points[-1]-points[0])/.060,1.)
                progress = smooth(elapsed/travel)
                desired = path_sample(points,progress)
                reference = path_sample(arms,progress)
                target, error, _ = wrist.solve(q,p,R,desired,orientation,reference)
                if error > .028:
                    target = reference
                if elapsed > travel+.25:
                    frame, observed = scene(control.s)
                    if frame is not None:
                        write_record(folder, f'contact-{attempt}', frame, observed)
                    enter('withdraw', t)
            else:
                back_time = max(np.linalg.norm(points[-1]-points[0])/.11,1.0)
                leg = 1.15
                if elapsed < back_time:
                    progress = 1-smooth(elapsed/back_time)
                    desired = path_sample(points,progress)
                    reference = path_sample(arms,progress)
                    target, error, _ = wrist.solve(q,p,R,desired,orientation,reference)
                    if error > .028:
                        target = reference
                else:
                    back = elapsed-back_time
                    k = min(int(back/leg),len(ingress)-2)
                    blend = smooth((back-k*leg)/leg)
                    target = (1-blend)*ingress[-1-k]+blend*ingress[-2-k]
                    if back > leg*(len(ingress)-1)+.35:
                        if args.verify_backoff:
                            back_cutoff = p[0]-.175
                            enter('backoff',t)
                        else:
                            enter('verify',t)
            actual, _ = wrist.pose(q,p,R)
            gravity = control.b.d.qfrc_bias[control.b.v[arm]] / control.p[arm]
            upper[arm] = np.clip(target+gravity, *control.b.limits[arm].T)
            if control.tick % 500 < 25:
                print(f' wrist actual={actual.round(3)} target={None if desired is None else desired.round(3)} '
                      f'joint_error={np.max(np.abs(q[arm]-target)):.2f}', flush=True)
        if phase == 'backoff':
            f = smooth((t-since)/1.25)
            ht = height+f*(.76-height)
            tilt = pitch+f*(.12-pitch)
            if t-since < 1.45:
                return [0.,0.,0.],upper,ht,(0.,tilt,0.)
            if p[0] > back_cutoff and t-since<4.3:
                return [-.21,0.,float(np.clip(-1.6*yaw,-.22,.22))],upper,.76,(0.,.12,0.)
            enter('view-settle',t)
        if phase == 'view-settle':
            if t-since < .9:
                return [0.,0.,0.],upper,.76,(0.,.12,0.)
            enter('verify',t)
        if phase == 'verify':
            frame, observed = scene(control.s)
            if (t-since > .32 and 'red' in observed and 'table' in observed
                    and observed['tick'] not in [row['tick'] for row in verified]):
                center = observed['red'][:2]
                z_above = observed['red'][2]-observed['table']
                near_blue = observed['blue_bounds']
                blue_bounds = saved_blue + np.mean(near_blue-saved_blue,axis=0)
                margins = np.minimum(center-blue_bounds[0], blue_bounds[1]-center)
                if args.verify_backoff:
                    red_bounds = observed['red_bounds']
                    margins = np.minimum(red_bounds[0]-near_blue[0],near_blue[1]-red_bounds[1])
                    full = (np.min(margins) > .004 and not observed['red_clipped']
                            and np.min(np.diff(red_bounds,axis=0)) > .041 and .05 < z_above < .105)
                    write_record(folder, f'verify-{len(verified)+1}', frame, observed)
                else:
                    full = np.all(margins > .043) and .045 < z_above < .105
                verified.append(dict(tick=observed['tick'], red=center.tolist(),
                                     blue=observed['blue'].tolist(), margins=margins.tolist(),
                                     height_above_table=z_above, full=bool(full)))
                print(' verify', verified[-1], flush=True)
                if len(verified) >= 4:
                    write_record(folder, 'after', frame, observed)
                    success = all(v['full'] for v in verified[-4:]) and np.max(
                        np.ptp(np.array([v['red'] for v in verified[-4:]]), axis=0)) < .012
                    finished = True
            if t-since > 2.0:
                finished = True
        if phase == 'verify' and args.verify_backoff:
            return np.zeros(3),upper,.76,(0.,.12,0.)
        return np.zeros(3), upper, height, (0.,pitch,0.)

    deadline = time.monotonic()+75
    while not finished and time.monotonic() < deadline and control.tick < (56000 if args.survey_approach else 32500):
        control.step(choose)
    pool.shutdown()
    result = dict(visual_success=bool(success), phase=phase, observations=verified,
                  last_sim_ms=control.tick, push_attempts=attempt,
                  foot_force_n=list(control.s.feet[1]) if control.s.feet else None)
    (folder/'result.json').write_text(json.dumps(result, indent=2))
    print('result', result, flush=True)
