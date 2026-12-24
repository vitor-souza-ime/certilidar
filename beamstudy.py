"""Decision-aware ray selection for simulated longitudinal control. Python 3.11, MetaDrive 0.4.3."""
from __future__ import annotations

import argparse
import csv
import hashlib
import importlib.metadata as md
import io
import json
import logging
import math
import multiprocessing
import os
import platform
import random
import sys
import time
import zipfile
from concurrent.futures import ProcessPoolExecutor, wait, FIRST_COMPLETED
from functools import lru_cache
from pathlib import Path

for name in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ[name] = "1"
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
import numpy as np

VERSION = "1.0.0"
HERE = Path(__file__).resolve().parent
N, R, BIN = 240, 50., .10
CLEAR = int(R / BIN)
DT = .1
EPS = .025
ANGLES = np.arange(N) * (2 * np.pi / N)
BEAMS = np.arange(N)
FRONT = np.argsort(np.minimum(BEAMS, N-BEAMS), kind="stable")
FIXED = {"dense240": BEAMS, "uniform120": BEAMS[::2], "uniform60": BEAMS[::4],
         "front60": FRONT[:60]}
PRIMARY = ("dense240", "uniform60", "front60", "risk60", "bounded60", "exact")
EXTRA = ("uniform120", "random60", "ordered60", "support")
ALL = PRIMARY + EXTRA
ROADS = ("SS", "SC", "CS", "CC", "rS", "RS", "X", "O")
DENSITIES = (.10, .22, .35)
# Separate seeds for smoke tests, development, validation, and the locked study.
PRESETS = {
    "smoke": (("SC",), (.22,), 1, 1100, 160, PRIMARY),
    "pilot": (("SS", "SC", "X", "O"), (.10, .35), 3, 2100, 400, PRIMARY),
    "check": (ROADS, (.22,), 2, 3100, 400, ALL),
    "paper": (ROADS, DENSITIES, 100, 11000, 400, PRIMARY),
    "ablation": (ROADS, DENSITIES, 100, 11000, 400, ("dense240","exact")+EXTRA),
}
TIMER = time.perf_counter_ns

def clip(x):
    return min(1., max(-1., float(x)))

def digest_bytes(data):
    return hashlib.sha256(data).hexdigest()

def canonical(x):
    return json.dumps(x, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()

def atomic_bytes(p, data):
    p = Path(p)
    p.parent.mkdir(parents=True, exist_ok=True)
    tmp = p.with_name(p.name + ".%d.tmp" % os.getpid())
    tmp.write_bytes(data)
    os.replace(tmp, p)

def save_json(p, obj):
    atomic_bytes(p, (json.dumps(obj, indent=2, sort_keys=True, allow_nan=False)+"\n").encode())

def read_json(path):
    return json.loads(Path(path).read_text("utf-8"))

def table_csv(path, rows):
    if rows:
        buf = io.StringIO(newline="")
        out = csv.DictWriter(buf, fieldnames=list(rows[0]))
        out.writeheader()
        out.writerows(rows)
        atomic_bytes(path, buf.getvalue().encode())

def quantize(distance):
    return np.minimum(CLEAR, np.maximum(0, np.floor(distance / BIN + .5))).astype(np.uint16)

@lru_cache(maxsize=130)
def geometry(k, junction=False):
    """Build the exact finite controller table and its per-direction minima."""
    d = np.arange(CLEAR+1) * BIN
    x = np.cos(ANGLES)[:, None] * d
    y = np.sin(ANGLES)[:, None] * d
    excess = np.maximum(0., np.abs(y - .5 * (k/400.) * x*x) - 1.10)
    # A no-return measurement and points behind the forward gate are inactive.
    z = np.where(x >= 2., x + 25.*excess, 1000.)
    if junction:
        # Soft caution for lateral intrusions. This is a heuristic control cost in metres.
        side = np.abs(y)
        caution = 5.0 + .65*x + .55*side + .40*np.abs(x-.8*side)
        z = np.minimum(z,np.where(x>=-1.e-10,caution,1000.))
    z[:, CLEAR] = 1000.
    lower = z.min(axis=1)
    order = np.lexsort((np.minimum(BEAMS, N-BEAMS), lower))
    return z, lower[order], order

def controller_state(speed, curvature, junction=False):
    k = max(-32, min(32, int(round(400.*curvature))))
    vmax = min(15., math.sqrt(3.7/max(.001, abs(k/400.))))
    if junction:
        vmax=min(vmax,6.5)
    return k, clip(.52*(vmax-speed)), 4.5 + 1.35*speed + .016*speed**2, int(junction)

def ceiling(z, free, desired):
    return min(free, clip((z-desired)/5.))

def choose(method, state, read, rng, tick, record=False):
    """The only object-sensing interface used by the policy is read(index_array).
    Returns command, rays, residual bound (or -1), batches and optional indices.
    """
    k, free, desired, zone = state
    z, lower, order = geometry(k, bool(zone))
    if method=="support":
        # Strong analytic alternative. Query the entire pre-observation support in one call.
        n = int(np.searchsorted(lower, desired+5.*free+1.e-10, side="right")) if free>-1 else 0
        ids=order[:n]
        u=ceiling(z[ids,read(ids)].min(),free,desired) if n else free
        return u,n,0.,int(n>0),ids if record else None
    if method in FIXED or method in ("random60", "ordered60"):
        ids = (rng.choice(N, 60, replace=False) if method == "random60" else
               order[:60] if method == "ordered60" else FIXED[method])
        q = read(ids)
        cmd = ceiling(z[ids, q].min(), free, desired)
        return cmd, len(ids), -1., 1, ids if record else None
    if method == "risk60":
        # A reproducible heuristic, not a reimplementation of a published system.
        scout = BEAMS[tick % 12::12]
        q0 = read(scout)
        d = (q0.astype(float)*BIN)
        nearest = ((BEAMS-tick%12+6)//12) % len(scout)
        directional = np.exp(3.*(np.cos(ANGLES-k*.018)-1.))
        score = directional * (1.+4.*np.maximum(0., 1.-d[nearest]/R))
        score[scout] = -1.
        ids = np.argsort(-score, kind="stable")[:40]
        best = min(z[scout, q0].min(), z[ids, read(ids)].min())
        return (ceiling(best, free, desired), 60, -1., 2,
                np.concatenate((scout,ids)) if record else None)
    if method not in ("bounded60", "exact"):
        raise ValueError(method)
    # A batch closes when every remaining ray has limited influence, or the cap binds.
    cap, eps = (60, EPS) if method == "bounded60" else (N, 0.)
    used, batches, cmd, gap = 0, 0, free, 0.
    while used < N:
        gap = max(0., cmd - ceiling(lower[used], free, desired))
        if gap <= eps or used >= cap:
            break
        # Query a short prefix first. Later batches skip provably irrelevant directions.
        needed = int(np.searchsorted(lower, desired + 5.*(cmd-eps), side="left"))
        end = min(cap, max(used+1, needed), used + (12 if not used else 48))
        ids = order[used:end]
        cmd = min(cmd, ceiling(z[ids, read(ids)].min(), free, desired))
        used, batches = end, batches+1
    if used == N:
        gap = 0.
    return cmd, used, gap, batches, order[:used] if record else None

class RaySource:
    """Use the same MetaDrive ray caster for all arms, with the requested directions only."""
    def __init__(self, env, counter=False):
        from metadrive.component.sensors.distance_detector import perceive
        self.perceive = perceive
        lidar = env.engine.get_sensor("lidar")
        self.mask = lidar.mask
        self.height = lidar.DEFAULT_HEIGHT
        self.ego = env.agent
        self.skip = set(self.ego.dynamic_nodes)
        self.world = env.engine.physics_world.dynamic_world
        if counter:
            self.world = RayCounter(self.world)
        self.calls = 0
        self.elapsed = 0

    def __call__(self, ids):
        t = TIMER()
        p, theta = self.ego.position, self.ego.heading_theta
        a, _, _ = self.perceive(np.empty(len(ids), dtype=float), None, self.mask,
                ANGLES[ids], R, theta, p[0], p[1], len(ids), self.height, self.world,
                self.skip, False, False, 0., 0., 0.)
        out = quantize(a*R)
        self.calls += len(ids)
        self.elapsed += TIMER()-t
        return out

class RayCounter:
    """Test double around the actual Bullet physics world, used only by the doctor."""
    def __init__(self, w):
        self.world, self.count, self.fallbacks = w, 0, 0
    def rayTestClosest(self, *a):
        self.count += 1
        return self.world.rayTestClosest(*a)
    def rayTestAll(self, *a):
        self.fallbacks += 1
        return self.world.rayTestAll(*a)

def wrap(angle):
    return (float(angle)+math.pi) % (2.*math.pi)-math.pi

class RouteFollower:
    """Ideal lane map and ego localization, no background object state."""

    def __call__(self, ego):
        nav = ego.navigation
        lanes = nav.current_ref_lanes
        pos = ego.position
        lane = ego.lane if ego.lane in lanes else min(lanes, key=lambda l: abs(l.local_coordinates(pos)[1]))
        s, lateral = lane.local_coordinates(pos)
        v = ego.speed
        zone = ("X", "O", "T")
        junction = (nav.current_road.block_ID() in zone or
            (nav.next_road is not None and nav.next_road.block_ID() in zone and lane.length-s < 18.))
        # Pure pursuit with a map preview and a rear axle reference.
        dist = 2.65+.24*v
        if s+dist > lane.length and nav.next_ref_lanes:
            la=nav.next_ref_lanes[min(lanes.index(lane),len(nav.next_ref_lanes)-1)]
            goal = la.position(min(s+dist-lane.length, la.length),0)
        else:
            goal = lane.position(s+dist,0)
        h=ego.heading_theta
        dx=goal[0]-pos[0]+ego.REAR_WHEELBASE*math.cos(h)
        dy=goal[1]-pos[1]+ego.REAR_WHEELBASE*math.sin(h)
        bend=2.*(dy*math.cos(h)-dx*math.sin(h))/max(.01, dx*dx+dy*dy)
        steer=math.atan((ego.FRONT_WHEELBASE+ego.REAR_WHEELBASE)*bend)/math.radians(ego.max_steering)
        look = max(4., min(12., v))
        far = s + look
        if far > lane.length and nav.next_ref_lanes:
            nxt = nav.next_ref_lanes[min(lanes.index(lane), len(nav.next_ref_lanes)-1)]
            end_heading = nxt.heading_theta_at(min(nxt.length, far-lane.length))
        else:
            end_heading = lane.heading_theta_at(min(far, lane.length))
        curvature = wrap(end_heading-ego.heading_theta)/look
        return clip(steer), controller_state(v, curvature, junction), float(lateral)

def make_env(road, density, start, count, horizon):
    from metadrive import MetaDriveEnv
    return MetaDriveEnv(dict(use_render=False, image_observation=False, log_level=logging.ERROR,
        map=road, store_map=False, traffic_density=density, random_traffic=False,
        start_seed=start, num_scenarios=count, horizon=horizon, force_destroy=True,
        random_spawn_lane_index=True, random_agent_model=False, decision_repeat=5,
        physics_world_step_size=.02, vehicle_config=dict(
            lidar=dict(num_lasers=0, num_others=0, distance=50),
            side_detector=dict(num_lasers=0), lane_line_detector=dict(num_lasers=0))))

def reset(env, seed):
    random.seed(seed)
    np.random.seed(seed)
    env.reset(seed=seed)
    v = env.agent
    assert v.config["lidar"]["num_lasers"] == 0 and v.config["lidar"]["num_others"] == 0
    # This fingerprint is for paired-run integrity only. It never reaches the controller.
    def desc(a):
        return [type(a).__name__, *[round(float(x), 4) for x in (*a.position, a.heading_theta,
                                                                 a.speed, a.LENGTH, a.WIDTH)]]
    tm = env.engine.traffic_manager
    cars = sorted(desc(other) for other in tm.spawned_objects.values())
    nav = v.navigation
    shape = []
    for start, nodes in env.current_map.road_network.graph.items():
        for end, lanes in nodes.items():
            for lane in lanes:
                shape.append([str(start), str(end), round(float(lane.length), 4),
                              *[round(float(x), 4) for x in lane.position(lane.length,0)]])
    return digest_bytes(canonical([desc(v), str(nav.checkpoints), sorted(shape), cars])), len(cars)

class TrackSource(RaySource):
    """Keep quantized intersections for post-episode audits. Never reveal unqueried values."""
    def __init__(self, env):
        super().__init__(env)
        self.row = np.full(N,-1,dtype=np.int16)
    def __call__(self, ids):
        out = super().__call__(ids)
        self.row[ids] = out
        return out

def replay(dense_rows, states, actions, seed):
    """Fixed-state comparisons, entirely after the last actuator command."""
    rng = np.random.default_rng(seed)
    rows = {}
    for t, (q, s) in enumerate(zip(dense_rows, states)):
        a = actions[t]
        if q.min() < 0:
            raise AssertionError("Incomplete dense scan")
        z, low, ranking = geometry(s[0],bool(s[3]))
        def residual(ids, candidate):
            unobserved = np.ones(N,dtype=bool)
            unobserved[ids] = False
            missing = unobserved[ranking]
            return max(0.,candidate-ceiling(low[missing.argmax()],*s[1:3])) if missing.any() else 0.
        for name in ALL:
            u, n, gap, _, ids = choose(name, s, q.__getitem__, rng, t, True)
            independent = residual(ids, u)
            if gap >= 0 and abs(gap-independent)>1.e-9:
                raise AssertionError("Bound and audit disagree")
            gap=independent
            err = u-a
            if err < -1.e-10 or (gap >= 0 and err > gap+1.e-10):
                raise AssertionError(f"Invalid one-sided bound at {t}: {name} {err} gap={gap}")
            if name in ("support","exact") and abs(err)>1.e-10:
                raise AssertionError("Uncapped early stop disagrees with dense reference")
            rows.setdefault(name,[]).append((n, err, gap))
            if name == "bounded60":
                budget = n
            if name == "exact":
                exact_count = n
        for name, ids in (("front_matched", FRONT[:budget]),
                          ("uniform_matched", (np.arange(budget)*N//max(1,budget))),
                          ("front_at_exact_n", FRONT[:exact_count])):
            pred = ceiling(z[ids, q[ids]].min(),*s[1:3]) if len(ids) else s[1]
            bound = residual(ids,pred)
            if pred-a < -1.e-10 or pred-a>bound+1.e-10:
                raise AssertionError("Invalid matched audit")
            rows.setdefault(name,[]).append((len(ids), pred-a, bound))
    results = {}
    for name, data in rows.items():
        n, err, bounds = np.array(data).T
        results[name] = dict(ticks=len(n), rays_mean=float(n.mean()),
              bound_mean=float(bounds.mean()), bound_max=float(bounds.max()),
              command_mae=float(abs(err).mean()), command_max=float(abs(err).max()),
              over_eps=int((err>EPS+1.e-10).sum()), nonzero=int((err>1.e-10).sum()),
              certified=int(((bounds>=0)&(bounds<=EPS+1.e-10)).sum()) if min(bounds)>=0 else None,
              violations=int((err>bounds+1.e-10).sum()) if min(bounds)>=0 else None)
    return results, rows

def record_name(road,density,seed,method):
    # Windows and default macOS file systems are case insensitive. Keep both ramp layouts.
    tag = {"rS": "ramp_lower_S", "RS": "ramp_upper_S"}.get(road, road)
    return f"{tag}_d{int(round(100*density)):02d}_s{seed:05d}_{method}"

def episode(env, spec, road, density, seed, method, directory, trace):
    stamp = record_name(road,density,seed,method)
    fingerprint, population = reset(env, seed)
    path = RouteFollower()
    read = TrackSource(env)
    rng = np.random.default_rng(seed)
    data, scans, states = [], [], []
    all_hits = dict(crash=False,crash_vehicle=False,crash_object=False,crash_building=False,
                    crash_human=False,crash_sidewalk=False,out_of_road=False,arrive_dest=False)
    t0 = TIMER()
    for tick in range(spec["horizon"]):
        read.calls = read.elapsed = 0
        read.row.fill(-1)
        st = TIMER()
        steer,state,lat = path(env.agent)
        guided = TIMER()
        u, n, gap, batches, _ = choose(method,state,read,rng,tick)
        decided = TIMER()
        if read.calls != n or np.count_nonzero(read.row>=0)!=n:
            raise AssertionError("Ray count or duplicates")
        if method == "exact" and gap > 1.e-10:
            raise AssertionError("Exact unresolved")
        if trace or method=="dense240":
            scans.append(read.row.copy())
        states.append(state)
        speed = float(env.agent.speed)
        px, py = env.agent.position
        sim_start = TIMER()
        _, _, done, truncated, info = env.step([steer,u])
        sim_end = TIMER()
        for key in all_hits:
            all_hits[key] |= bool(info.get(key,False))
        data.append((tick,float(px),float(py),speed,steer,u,lat,n,gap,batches,
                     (decided-st)/1000., read.elapsed/1000., (decided-guided-read.elapsed)/1000.,
                     (guided-st)/1000., (sim_end-sim_start)/1000.,float(info["route_completion"]),
                     int(info["crash"]),int(info["out_of_road"])))
        if done or truncated or all_hits["crash"] or all_hits["out_of_road"]:
            break
    wall = (TIMER()-t0)/1.e9
    fields = "tick x_m y_m v_mps steer accel_cmd lateral_m rays bound batches loop_us cast_us select_control_us guidance_us env_us progress crash out_of_road".split()
    a = np.asarray(data, dtype=np.float64)
    c = dict(zip(fields,a.T))
    # Timing excludes the first 10 decisions. Every physical outcome uses the full run.
    steady = a[min(10,len(a)-1):]
    post = dict(zip(fields,steady.T))
    ok = all_hits["arrive_dest"] and not (all_hits["crash"] or all_hits["out_of_road"])
    summary = dict(scenario=stamp.rsplit("_",1)[0], road=road, density=density, seed=seed,
                   method=method, initial_sha256=fingerprint, n_background=population,
                   trajectory_sha256=digest_bytes(np.round(a[:,:7],6).astype("<f8").tobytes()),
                   steps=len(a), sim_s=len(a)*DT, success=int(ok),
                   **{k:int(val) for k,val in all_hits.items()},
                   timeout=int(bool(truncated or info.get("max_step",False)) and not any(all_hits.values())),
                   progress=float(c["progress"][-1]), mean_speed_mps=float(c["v_mps"].mean()),
                   lateral_rmse_m=float(np.sqrt(np.mean(c["lateral_m"]**2))),
                   brake_fraction=float((c["accel_cmd"]<-.1).mean()),
                   command_tv_per_step=float(np.abs(np.diff(c["accel_cmd"])).sum()/len(a)),
                   rays_total=int(c["rays"].sum()), rays_mean=float(c["rays"].mean()),
                   batches_mean=float(c["batches"].mean()), wall_s=wall, timed_steps=len(steady))
    for label in ("loop_us","cast_us","select_control_us","guidance_us","env_us"):
        summary[label+"_mean"] = float(post[label].mean())
    summary["cycle_us_mean"] = float((post["loop_us"]+post["env_us"]).mean())
    for pct in (50,95,99):
        summary[f"loop_us_p{pct}"] = float(np.percentile(post["loop_us"],pct))
    cert = method in ("bounded60","exact","support")
    summary.update(certificate_fraction=float((c["bound"]<=EPS+1.e-10).mean()) if cert else None,
                   unresolved_steps=int((c["bound"]>EPS+1.e-10).sum()) if cert else None,
                   bound_max=float(c["bound"].max()) if cert else None)
    audit, extra = {}, {}
    if method=="dense240":
        audit, extra = replay(scans,states,c["accel_cmd"],seed)
    trace_id = None
    if trace:
        buf=io.BytesIO()
        np.savez_compressed(buf, ticks=a, fields=np.array(fields),
              returns=np.array(scans,dtype=np.int16), controller=np.array(states),
              **{"audit_"+name:np.asarray(v) for name,v in extra.items()})
        trace_id=digest_bytes(buf.getvalue())
        atomic_bytes(directory/"traces"/(stamp+".npz"),buf.getvalue())
    obj=dict(summary=summary, trace_sha256=trace_id, same_state=audit, signature=spec["signature"])
    obj["checksum"]=digest_bytes(canonical(obj))
    save_json(directory/"records"/(stamp+".json"),obj)
    return summary

def warm():
    for k in range(-32,33):
        geometry(k)
        geometry(k, True)

def run_block(job):
    spec, folder, road, density, seeds = job
    root = Path(folder)
    warm()
    env = make_env(road, density, spec["start"],spec["count"],spec["horizon"])
    n=0
    try:
        for seed, todo in seeds:
            hashes=set()
            for method in todo:
                trace = spec["trace"]=="all" or (spec["trace"]=="sample" and seed==spec["start"])
                s = episode(env,spec,road,density,seed,method,root,trace)
                hashes.add(s["initial_sha256"])
                n+=1
            if len(hashes)>1:
                raise RuntimeError(f"Initial scene mismatch: {road} density {density} seed {seed}")
    finally:
        env.close()
    return n

def plan(spec):
    for road in spec["roads"]:
        for density in spec["densities"]:
            for seed in range(spec["start"],spec["start"]+spec["count"]):
                # Balance execution order without changing sensor randomness.
                methods=list(spec["methods"])
                random.Random(f"{road}-{density}-{seed}-order").shuffle(methods)
                for method in methods:
                    yield road,density,seed,method

def validated(root,spec,check_trace=True):
    entries, hashes = {}, {}
    for params in plan(spec):
        stamp = record_name(*params)
        path = root/"records"/(stamp+".json")
        if not path.exists():
            continue
        obj=read_json(path)
        if obj.pop("checksum","")!=digest_bytes(canonical(obj)) or obj["signature"]!=spec["signature"]:
            raise ValueError(f"Invalid result {path}. Preserve it separately and rerun this profile.")
        s=obj["summary"]
        if (s["road"],s["density"],s["seed"],s["method"])!=params:
            raise ValueError("Mislabeled record "+str(path))
        h=hashes.setdefault(params[:3],s["initial_sha256"])
        if h!=s["initial_sha256"]:
            raise RuntimeError("Initial scene mismatch in "+stamp)
        if obj["trace_sha256"] and check_trace:
            file=root/"traces"/(stamp+".npz")
            if not file.exists() or digest_bytes(file.read_bytes())!=obj["trace_sha256"]:
                raise RuntimeError("Missing or modified trace: "+str(file))
        entries[params]=obj
    return entries

def run_tasks(spec,root,workers):
    existing=validated(root,spec)
    groups={}
    total=0
    for p in plan(spec):
        total+=1
        if p not in existing:
            road,density,seed,method=p
            groups.setdefault((road,density),{}).setdefault(seed,[]).append(method)
    jobs=[]
    for (road,density), seeds in groups.items():
        pairs=list(seeds.items())
        # Bound process memory and stop/restart overhead. A pair always runs on a single worker.
        chunk=5 if len(pairs)>10 else max(1,math.ceil(len(pairs)/workers))
        for i in range(0,len(pairs),chunk):
            jobs.append((spec,str(root),road,density,pairs[i:i+chunk]))
    base=len(existing)
    print(f"Verified {base}/{total} existing episodes. Workers: {workers}. Folder: {root}",flush=True)
    if not jobs:
        return
    t0=time.monotonic()
    def progress():
        n=sum(1 for _ in (root/"records").glob("*.json"))
        seconds=time.monotonic()-t0
        eta=round(seconds*(total-n)/(n-base)) if n>base else None
        fmt=lambda x: f"{int(x)//3600:02d}:{int(x)//60%60:02d}:{int(x)%60:02d}"
        print(f"{n}/{total} episodes | {100*n/total:.1f}% | elapsed {fmt(seconds)} | ETA {fmt(eta) if eta!=None else 'estimating'}",flush=True)
    with ProcessPoolExecutor(max_workers=min(workers,len(jobs)),
                             mp_context=multiprocessing.get_context("spawn")) as pool:
        queue=iter(jobs)
        pending=set()
        try:
            while True:
                while len(pending)<2*workers and (item:=next(queue,None)) is not None:
                    pending.add(pool.submit(run_block,item))
                if not pending:
                    break
                finished,pending=wait(pending,timeout=8,return_when=FIRST_COMPLETED)
                for fut in finished:
                    fut.result()
                progress()
        except BaseException:
            for f in pending:
                f.cancel()
            raise

def metadata():
    import psutil
    from metadrive.version import asset_version
    packages={p:md.version(p) for p in ("metadrive-simulator","panda3d","numpy","gymnasium",
                                        "scipy","shapely","matplotlib","pygame","opencv-python")}
    if packages["metadrive-simulator"]!="0.4.3" or asset_version()!="0.4.3":
        raise RuntimeError("This protocol uses MetaDrive 0.4.3 and matching assets. Run setup first.")
    return dict(platform=platform.platform(),cpu=platform.processor() or platform.machine(),
        python=platform.python_version(),logical_cores=os.cpu_count(),
        ram_gib=round(psutil.virtual_memory().total/2**30,1),
        packages=packages, assets=asset_version())

def prepare(profile,root,workers,count=None,horizon=None,trace="sample"):
    roads,ds,n,start,h,methods=PRESETS[profile]
    if count is not None and not (1<=count<=n):
        raise ValueError("Seed count must be between 1 and the preset limit")
    if horizon is not None and not 20<=horizon<=h:
        raise ValueError("Horizon must be between 20 and the preset limit")
    source=Path(__file__).read_text("utf-8").split("\ndef metadata():")[0]
    spec=dict(version=VERSION,profile=profile,roads=list(roads),densities=list(ds),methods=list(methods),
       start=start,count=count or n,horizon=horizon or h,eps=EPS,range_m=R,dt=DT,
       bin_m=BIN,trace=trace,workers=workers,code_sha256=digest_bytes(source.encode()),system=metadata())
    spec["episodes"]=len(list(plan(spec)))
    spec["signature"]=digest_bytes(canonical(spec))
    root.mkdir(parents=True,exist_ok=True)
    config=root/"manifest.json"
    if config.exists():
        old=read_json(config)
        if old!=spec:
            changed=", ".join(k for k in spec if spec[k]!=old.get(k))
            raise RuntimeError(f"Run settings changed ({changed}). Resume with the original settings or use --output NEW_FOLDER.")
    else:
        if any((root/"records").glob("*.json")):
            raise RuntimeError("No manifest for existing records. Use --output NEW_FOLDER.")
        save_json(config,spec)
        table_csv(root/"plan.csv",[dict(road=a,density=b,seed=c,method=d) for a,b,c,d in plan(spec)])
    return spec

def selftest():
    for roads, ds, count, start, horizon, methods in PRESETS.values():
        stamps = [record_name(a,b,c,d).casefold() for a in roads for b in ds
                  for c in range(start,start+count) for d in methods]
        assert len(set(stamps))==len(stamps)
    rng=np.random.default_rng(614763)
    witness=0
    for j in range(3000):
        s=controller_state(float(rng.uniform(0,21)),float(rng.uniform(-.09,.09)),j%2==1)
        q=rng.integers(0,CLEAR+1,size=N)
        q[rng.random(N)<(j%10)*.1]=CLEAR
        if j%37==0:
            q.fill(CLEAR)
        full=choose("dense240",s,q.__getitem__,rng,j)[0]
        for m in ("bounded60","exact","support","risk60","ordered60"):
            u,n,g,_,ids=choose(m,s,q.__getitem__,rng,j,True)
            assert len(np.unique(ids))==n
            assert u>=full-1.e-10
            assert g<0 or u-full<=g+1.e-10
            if m in ("exact","support"):
                assert abs(u-full)<1.e-10
            if m=="bounded60":
                assert n<=60
                z,_,_=geometry(s[0],bool(s[3]))
                # Construct a worst case by choosing each unobserved bin independently.
                worst=z.argmin(axis=1)
                worst[ids]=q[ids]
                low=choose("dense240",s,worst.__getitem__,rng,j)[0]
                assert abs((u-low)-g)<1.e-9
                witness+=int(g>EPS)
    assert witness>0
    print(f"PASS: 3,000 synthetic states, 15,000 comparisons. {witness} unresolved worst-case examples.")
    return witness

def doctor():
    from metadrive.component.sensors.distance_detector import DistanceDetector
    print("Checking the real MetaDrive engine and the ray budget...")
    print(metadata())
    selftest()
    env=make_env("SS",.35,1601,1,110)
    checks=active=fallbacks=0
    try:
        fingerprint,npc=reset(env,1601)
        route=RouteFollower()
        rng=np.random.default_rng(33)
        src=RaySource(env,True)
        for i in range(100):
            steer,s,lat=route(env.agent)
            sensor=env.engine.get_sensor("lidar")
            raw=DistanceDetector.perceive(sensor,env.agent,env.engine.physics_world.dynamic_world,
                                          N,R,height=sensor.DEFAULT_HEIGHT).cloud_points
            q=quantize(np.asarray(raw)*R)
            active+=int(np.any(q<CLEAR))
            if not np.array_equal(q,src(BEAMS)):
                raise AssertionError("Different rays from the native unmasked detector")
            for name in ALL:
                start=src.world.count
                u,n,g,b,ids=choose(name,s,src,rng,i,True)
                if src.world.count-start!=n:
                    raise AssertionError("Budget was exceeded")
                z=geometry(s[0],bool(s[3]))[0]
                expected=ceiling(z[ids,q[ids]].min(),*s[1:3]) if n else s[1]
                if abs(expected-u)>1.e-10:
                    raise AssertionError("Native and selected returns disagree")
                checks+=1
            _,_,done,trunc,_=env.step([steer,choose("dense240",s,q.__getitem__,rng,i)[0]])
            if done or trunc:
                break
        if active==0 or not npc or checks<200:
            raise AssertionError("No meaningful ray hits during the engine test")
        if reset(env,1601)[0]!=fingerprint:
            raise AssertionError("The initial scene did not repeat")
        fallbacks=src.world.fallbacks
    finally:
        env.close()
    print(f"PASS: {checks} real simulator comparisons, {active} ticks with hits. "
          f"Extra self-hit filtering calls: {fallbacks}. Scene fingerprint repeated.")

def mean_field(seq,field):
    v=[r[field] for r in seq if r.get(field) is not None]
    return float(np.mean(v)) if v else None

def summarize(group):
    s=dict(episodes=len(group),steps=sum(r["steps"] for r in group))
    for key in ("success","crash","crash_vehicle","out_of_road","timeout"):
        s[key+"_n"]=sum(r[key] for r in group)
        s[key+"_rate"]=s[key+"_n"]/len(group)
    for key in ("progress","rays_mean","loop_us_mean","cast_us_mean","select_control_us_mean",
                "loop_us_p95","loop_us_p99","env_us_mean","cycle_us_mean","mean_speed_mps",
                "command_tv_per_step","lateral_rmse_m","certificate_fraction","batches_mean"):
        s[key]=mean_field(group,key)
    s["tick_weighted_rays"]=sum(r["rays_total"] for r in group)/s["steps"]
    s["rays_saved_pct"]=100.*(1.-s["rays_mean"]/N)
    return s

def paired_stats(rows):
    # Block on the seed, keeping its full panel of layouts and densities together.
    grid={}
    for r in rows:
        grid.setdefault(r["method"],{})[r["scenario"]]=r
    contrasts=[(m,base) for m in ("exact","bounded60") for base in grid if m!=base]
    values=[]
    for method,baseline in contrasts:
        if method not in grid:
            continue
        ids=sorted(set(grid[method]) & set(grid[baseline]))
        if not ids:
            continue
        aa=[grid[method][k] for k in ids]
        bb=[grid[baseline][k] for k in ids]
        seeds=sorted(set(r["seed"] for r in aa))
        indexes=[np.flatnonzero(np.array([r["seed"] for r in aa])==seed) for seed in seeds]
        rng=np.random.default_rng(87321)
        boot=rng.integers(len(seeds),size=(3000,len(seeds))) if len(seeds)>=10 else None
        for field in ("rays_mean","loop_us_mean","loop_us_p95","cycle_us_mean","success",
                      "crash","out_of_road","progress","command_tv_per_step"):
            delta=np.array([a[field]-b[field] for a,b in zip(aa,bb)])
            blocks=np.array([delta[i].mean() for i in indexes])
            ci=(None,None)
            if boot is not None and np.ptp(blocks)>0:
                ci=np.quantile(blocks[boot].mean(axis=1),[.025,.975])
            values.append(dict(method=method,reference=baseline,metric=field,n_pairs=len(aa),
              seed_blocks=len(seeds),delta=float(delta.mean()),ci_low=ci[0],ci_high=ci[1],
              n_greater=int((delta>1.e-10).sum()),n_less=int((delta< -1.e-10).sum()),
              n_tied=int((abs(delta)<=1.e-10).sum())))
    return values


def age_stress(root):
    """Offline sensitivity only. Give the first adaptive batch older observations."""
    rows=[]
    for path in sorted((root/"traces").glob("*_dense240.npz")):
        with np.load(path,allow_pickle=False) as tr:
            ticks=tr["ticks"]
            scans=tr["returns"]
            states=tr["controller"]
            u_ref=ticks[:,list(tr["fields"]).index("accel_cmd")]
            for lag in (0,1,2,5):
                # Use identical target ticks in all four conditions.
                errors=[]
                for t in range(5,len(ticks)):
                    k,free,h,zone=states[t]
                    state=(int(k),free,h,int(zone))
                    calls=0
                    def read(ids):
                        nonlocal calls
                        calls+=1
                        return scans[t-lag if calls==1 else t,ids]
                    u,n,g,b,_=choose("exact",state,read,None,t)
                    if g>1.e-10 or (lag==0 and abs(u-u_ref[t])>1.e-10):
                        raise AssertionError("Invalid zero-lag control or internal stopping bound")
                    errors.append((u-u_ref[t],n,b))
                if not errors:
                    continue
                diff,rays,batches=np.array(errors).T
                rows.append(dict(trace=path.stem,lag_ms=int(round(1000*lag*DT)),ticks=len(diff),
                    command_mae=float(np.abs(diff).mean()),command_max=float(np.abs(diff).max()),
                    above_dense=int((diff>EPS+1.e-10).sum()),below_dense=int((diff< -EPS-1.e-10).sum()),
                    rays_mean=float(rays.mean()),batches_mean=float(batches.mean())))
    if not rows:
        return
    table_csv(root/"age_by_trace.csv",rows)
    totals=[]
    for lag in sorted({r["lag_ms"] for r in rows}):
        group=[r for r in rows if r["lag_ms"]==lag]
        n=sum(r["ticks"] for r in group)
        above=sum(r["above_dense"] for r in group)
        below=sum(r["below_dense"] for r in group)
        totals.append(dict(lag_ms=lag,traces=len(group),ticks=n,above_dense=above,below_dense=below,
            over_eps_rate=(above+below)/n,command_max=max(r["command_max"] for r in group),
            command_mae=sum(r["ticks"]*r["command_mae"] for r in group)/n))
    table_csv(root/"age_summary.csv",totals)


def analyze(root, spec=None, graphics=True):
    if spec is None:
        spec=read_json(root/"manifest.json")
    entries=validated(root,spec)
    if not entries:
        raise RuntimeError("No complete episodes available")
    rows=[e["summary"] for e in entries.values()]
    complete=len(rows)==spec["episodes"]
    if not complete:
        table_csv(root/"partial_episodes.csv",rows)
        raise RuntimeError(f"Only {len(rows)}/{spec['episodes']} complete. Resume before comparing.")
    (root/"partial_episodes.csv").unlink(missing_ok=True)
    table_csv(root/"episodes.csv",rows)
    summary=[dict(method=m,**summarize([s for s in rows if s["method"]==m])) for m in spec["methods"]]
    cells=[dict(road=road,density=d,method=m,
                **summarize([s for s in rows if s["method"]==m and s["road"]==road and s["density"]==d]))
           for road in spec["roads"] for d in spec["densities"] for m in spec["methods"]]
    table_csv(root/"summary.csv",summary)
    table_csv(root/"by_condition.csv",cells)
    table_csv(root/"paired.csv",paired_stats(rows))
    audit=[]
    for p,obj in entries.items():
        for name,metrics in obj["same_state"].items():
            audit.append(dict(road=p[0],density=p[1],seed=p[2],method=name,**metrics))
    table_csv(root/"same_state.csv",audit)
    by_method=[]
    for name in sorted(set(r["method"] for r in audit)):
        group=[r for r in audit if r["method"]==name]
        total=sum(r["ticks"] for r in group)
        row=dict(method=name,ticks=total,trajectories=len(group))
        for field in ("rays_mean","command_mae","bound_mean"):
            row[field]=sum(r["ticks"]*r[field] for r in group)/total
        for field in ("command_max","bound_max"):
            row[field]=max(r[field] for r in group)
        for field in ("nonzero","over_eps","certified","violations"):
            row[field]=sum(r[field] for r in group)
        row["coverage"]=row["certified"]/total
        by_method.append(row)
    table_csv(root/"audit_summary.csv",by_method)
    # Check trajectories separately. Equality at identical inputs does not imply deterministic physics.
    by_case={(r["scenario"],r["method"]):r for r in rows}
    fingerprints=[]
    for (case,m),r in by_case.items():
        if m=="dense240" or (case,"dense240") not in by_case:
            continue
        ref=by_case[case,"dense240"]
        fingerprints.append(dict(scenario=case,method=m,
                              same_trajectory=int(ref["trajectory_sha256"]==r["trajectory_sha256"]),
                              same_initial=int(ref["initial_sha256"]==r["initial_sha256"]),
                              delta_success=r["success"]-ref["success"],delta_crash=r["crash"]-ref["crash"]))
    table_csv(root/"pair_audit.csv",fingerprints)
    lines=["MetaDrive | "+spec["profile"].upper()+" | "+str(len(rows))+" completed episodes",
           f"Seed blocks: {spec['count']}    Matched scenes: {len(rows)//len(summary)}    Workers: {spec['workers']}",
           "Closed loop. Unweighted episode means. Loop = guidance + selection + sensing + longitudinal decision.",
           "Method          Rays      Loop us     Success    Crash     Exit     Progress"]
    for r in summary:
        lines.append(f"{r['method']:<14} {r['rays_mean']:6.2f}  {r['loop_us_mean']:10.2f}   "
                     f"{r['success_rate']:8.1%} {r['crash_rate']:8.1%} {r['out_of_road_rate']:8.1%} {r['progress']:10.1%}")
    lines+=["","Same-state replay on dense trajectories. All computations run after each dense episode.",
            "Method            Ticks   MAE          Above tolerance    Certified    Bound failures"]
    for r in by_method:
        lines.append(f"{r['method']:<17} {r['ticks']:6d}  {r['command_mae']:.7f}  {r['over_eps']:16d}   "
                     f"{r['coverage']:9.2%}    {r['violations']:5d}")
    lines+=["","The bound concerns one normalized longitudinal command on a frozen scene.",
            "It does not certify safe driving, the next state, physical sensor speed or energy use.",
            "An absent interval in paired.csv indicates <10 seed blocks or a constant contrast.",
            "No absence of adverse events should be interpreted as proof of equivalence.",
            "Timing in parallel runs is exploratory. Confirm on an idle machine with one worker."]
    atomic_bytes(root/"report.txt",("\n".join(lines)+"\n").encode())
    print("\n".join(lines))
    age_stress(root)
    if graphics:
        draw(root,summary,by_method,spec)
    archive=root/"share.zip"
    include = ["manifest.json","plan.csv","episodes.csv","summary.csv","by_condition.csv",
           "paired.csv","same_state.csv","audit_summary.csv","pair_audit.csv","report.txt",
           "age_by_trace.csv","age_summary.csv"]
    if graphics:
        include.extend(["overview.png","overview.pdf","scan_example.png"])
    paths=[root/name for name in include if (root/name).is_file()]
    tmp=root/"share.tmp"
    with zipfile.ZipFile(tmp,"w",zipfile.ZIP_DEFLATED,compresslevel=6) as zf:
        for f in paths:
            zf.write(f,f.name)
        zf.write(Path(__file__),"beamstudy.py")
    os.replace(tmp,archive)
    print("Compact archive:",archive,flush=True)
    return summary,by_method


def draw(root, summary, by_method, spec):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.ticker import MaxNLocator
    audit={a["method"]:a for a in by_method}
    labels=[s["method"] for s in summary]
    color={"exact":"#00786d","bounded60":"#ae5516","dense240":"#193755","support":"#246c9d"}
    ink="#162e45"
    colors=[color.get(k,"#708ca5") for k in labels]
    y=np.arange(len(labels))
    height=2.4+.44*len(labels)
    fig, axes=plt.subplots(1,3, figsize=(12.2,height),sharey=True)
    fig.subplots_adjust(left=.125,right=.975,bottom=.9/height,top=1-1.25/height,wspace=.13)
    fig.text(.027,1-.34/height,"LiDAR queries and longitudinal control",weight="bold",size=17,color=ink)
    fig.text(.027,1-.63/height,
        f"{spec['profile'].upper()}    /    {spec['episodes']:,} episodes    /    "
        f"{len(labels)} methods    /    {spec['workers']} worker(s)    /    "
        f"{audit['dense240']['ticks']:,} reference decisions",size=10,color="#435b72")
    values=[
       ("Mean rays per decision", [r["rays_mean"] for r in summary],1),
       ("Mean control time (µs)", [r["loop_us_mean"] for r in summary],1),
       ("Command errors above 0.025 (%)", [100*audit[k]["over_eps"]/audit[k]["ticks"] for k in labels],2)]
    for j,(ax,(title,vals,decimals)) in enumerate(zip(axes, values)):
        ax.barh(y,vals,color=colors,height=.54,zorder=2)
        ax.set_xlim(0,max(1,max(vals))*1.29)
        ax.set_ylim(len(labels)-.41,-.59)
        ax.set_yticks(y,labels)
        ax.set_title(title,fontsize=10.5,color=ink,pad=11,loc="left",weight="bold")
        ax.tick_params(length=0,labelsize=9,colors=ink,pad=6)
        ax.xaxis.set_major_locator(MaxNLocator(nbins=4))
        ax.grid(axis="x",color="#e6ebf0",lw=.8,zorder=0)
        for k,v in enumerate(vals):
            ax.annotate(f"{v:.{decimals}f}",(v,k),xytext=(4,0),textcoords="offset points",
                        va="center",fontsize=9,color=ink)
        for spine in ax.spines.values():
            spine.set_visible(False)
    fig.text(.027,.24/height,"Rays and time are episode means in closed loop. Errors use identical recorded states from dense240. "
             "Control time excludes simulation stepping.",color="#435b72",size=9)
    for ext in ("png","pdf"):
        fig.savefig(root/("overview."+ext),dpi=190,facecolor="white")
    plt.close(fig)
    # Take the largest recorded deviation among saved traces.
    # The example is explicitly diagnostic and is not a random sample of effect size.
    best=None
    for path in sorted((root/"traces").glob("*_dense240.npz")):
        with np.load(path,allow_pickle=False) as tr:
            err=tr["audit_bounded60"][:,1]
            i=int(np.argmax(err))
            q=tr["returns"][i]
            key=(float(err[i]),int((q<CLEAR).sum()))
            if best is None or key>best[0]:
                best=key,path.stem,i,q.copy(),tr["controller"][i].copy()
    if best is None:
        return
    key,stamp,t,q,s=best
    state=(int(s[0]),s[1],s[2],int(s[3]))
    fig,axes=plt.subplots(1,3,figsize=(12,4.8),sharex=True,sharey=True)
    fig.subplots_adjust(left=.065,right=.985,top=.74,bottom=.19,wspace=.08)
    fig.text(.032,.914,"Which directions changed the command?",size=16,weight="bold",color=ink)
    fig.text(.032,.85,f"{stamp}   /   tick {t}   /   largest capped error among saved dense scans "
                f"({key[0]:.4f})",color="#435b72",size=10)
    d=q*BIN
    x=np.cos(ANGLES)*d
    y=np.sin(ANGLES)*d
    for ax,name in zip(axes,("dense240","exact","bounded60")):
        u,n,b,_,ids=choose(name,state,q.__getitem__,None,t,True)
        ax.set_aspect("equal","box")
        c=color[name]
        ax.set_facecolor("#f6f8fa")
        ax.plot(np.vstack((np.zeros(n),x[ids])),np.vstack((np.zeros(n),y[ids])),
                color=c,alpha=.37,lw=.48)
        ax.scatter(x[q<CLEAR],y[q<CLEAR],s=11,c="#abb9c7",edgecolors="none",zorder=3)
        hit=ids[q[ids]<CLEAR]
        ax.scatter(x[hit],y[hit],s=13,color=c,edgecolors="none",zorder=4)
        ax.scatter([0],[0],marker=">",color="#131920",s=39,zorder=5)
        ax.set(xlim=(-52,52),ylim=(-52,52),xticks=[-50,-25,0,25,50],yticks=[-50,-25,0,25,50])
        ax.set_title(f"{name}    /    {n} rays    /    u = {u:.3f}",fontsize=10,color=c,pad=10,weight="bold")
        ax.tick_params(labelsize=8,length=0,pad=5,colors=ink)
        for spine in ax.spines.values():
            spine.set_visible(False)
    axes[0].set_ylabel("Left (m)",color=ink,size=9)
    fig.text(.5,.086,"Forward (m)",ha="center",color=ink,size=9)
    fig.text(.032,.029,"The black marker is the ego vehicle. Colors show requested rays and hits. Gray dots show other dense hits for this illustration only.",color="#435b72",size=9)
    fig.savefig(root/"scan_example.png",dpi=180,facecolor="white")
    plt.close(fig)


def sensor_check(root):
    """Matched observations against the stock, privileged MetaDrive broad phase."""
    info=metadata()
    warm()
    methods=["dense240","support","exact","native_mask"]
    rows=[]
    for j,road in enumerate(("SS","SC","X","O")):
        seed=4100+j
        env=make_env(road,.35,seed,1,240)
        try:
            scene,population=reset(env,seed)
            route=RouteFollower()
            src=RaySource(env,True)
            lidar=env.engine.get_sensor("lidar")
            if not lidar.enable_mask:
                raise RuntimeError("Default MetaDrive mask unexpectedly disabled")
            order=random.Random(911+j)
            for tick in range(240):
                steer,state,_=route(env.agent)
                names=methods.copy()
                order.shuffle(names)
                measured={}
                for name in names:
                    c0=src.world.count
                    f0=src.world.fallbacks
                    start=TIMER()
                    if name=="native_mask":
                        cloud,_=lidar.perceive(env.agent,src.world,N,R,height=lidar.DEFAULT_HEIGHT)
                        q=quantize(np.asarray(cloud)*R)
                        u=choose("dense240",state,q.__getitem__,None,tick)[0]
                    else:
                        u,n,_,_,_=choose(name,state,src,None,tick)
                    dt=(TIMER()-start)/1000.
                    count=src.world.count-c0
                    if name!="native_mask" and count!=n:
                        raise AssertionError("Instrumented sensor call count mismatch")
                    measured[name]=(u,count,dt,src.world.fallbacks-f0)
                ref=measured["dense240"][0]
                for name in methods:
                    u,count,dt,extra=measured[name]
                    if name in ("support","exact") and abs(u-ref)>1.e-10:
                        raise AssertionError("Incorrect exact match")
                    rows.append(dict(road=road,seed=seed,tick=tick,method=name,initial_sha256=scene,
                        n_background=population,command=u,error_abs=abs(u-ref),rays=count,
                        extra_ray_test_all=extra,sense_decide_us=dt,steady=int(tick>=10)))
                _,_,done,trunc,step=env.step([steer,ref])
                if done or trunc or step["crash"] or step["out_of_road"]:
                    break
        finally:
            env.close()
        print(f"Checked {road} on {tick+1} identical states ({j+1}/4).",flush=True)
    summary=[]
    for name in methods:
        sample=[r for r in rows if r["method"]==name]
        times=[r["sense_decide_us"] for r in sample if r["steady"]]
        res=dict(method=name,ticks=len(sample),rays_mean=mean_field(sample,"rays"),
                 extra_ray_test_all=sum(r["extra_ray_test_all"] for r in sample),
                 time_mean_us=float(np.mean(times)),time_p95_us=float(np.percentile(times,95)),
                 differing=sum(r["error_abs"]>1.e-10 for r in sample),
                 over_eps=sum(r["error_abs"]>EPS+1.e-10 for r in sample))
        summary.append(res)
        print(f"{name:<14} {res['rays_mean']:7.2f} rays    {res['time_mean_us']:8.2f} us    "
              f"{res['differing']} different commands")
    table_csv(root/"sensor_ticks.csv",rows)
    table_csv(root/"sensor_summary.csv",summary)
    save_json(root/"sensor_environment.json",dict(system=info,version=VERSION,
        source_sha256=digest_bytes(Path(__file__).read_bytes())))
    with zipfile.ZipFile(root/"share.zip","w",zipfile.ZIP_DEFLATED) as out:
        for name in ("sensor_ticks.csv","sensor_summary.csv","sensor_environment.json"):
            out.write(root/name,name)
        out.write(Path(__file__),"beamstudy.py")
    print("Completed the optional sensor check.",root)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile",choices=["doctor","selftest",*PRESETS,"sensor","report"])
    parser.add_argument("--workers",type=int,default=1,help="Parallel simulator processes (default 1)")
    parser.add_argument("--seeds",type=int,help="Reduce the number of seeds per layout and density")
    parser.add_argument("--horizon",type=int,help="Shorten a run in simulation steps (minimum 20)")
    parser.add_argument("--trace",choices=["none","sample","all"], default="sample")
    parser.add_argument("--output",type=Path,help="Dedicated folder, defaults to results/PROFILE")
    parser.add_argument("--no-plots",action="store_true")
    args=parser.parse_args()
    if not __debug__:
        parser.error("Use the standard Python interpreter without -O.")
    if args.profile=="selftest":
        selftest()
        return
    if args.profile=="doctor":
        doctor()
        return
    if args.profile=="report" and not args.output:
        parser.error("Choose --output results/pilot or another completed experiment.")
    if not 1<=args.workers<=min(61,os.cpu_count() or 1):
        parser.error("--workers must be positive and no greater than available logical CPUs or 61.")
    if args.profile in ("sensor","report") and (args.workers!=1 or args.seeds or args.horizon or args.trace!="sample"):
        parser.error("These options are only valid for episode profiles.")
    root=(args.output or (HERE/"results"/args.profile)).resolve()
    if args.profile=="report" and not (root/"manifest.json").is_file():
        parser.error(f"No run manifest at {root}")
    root.mkdir(parents=True,exist_ok=True)
    from filelock import FileLock, Timeout
    lock=FileLock(str(root/".running.lock"),timeout=0)
    try:
        with lock:
            if args.profile=="sensor":
                if (root/"manifest.json").exists():
                    parser.error("Select a separate output folder for the sensor check.")
                sensor_check(root)
                return
            if (root/"sensor_environment.json").exists():
                parser.error("Select a separate output folder for episode profiles.")
            if args.profile=="report":
                spec=read_json(root/"manifest.json")
                payload={k:v for k,v in spec.items() if k!="signature"}
                if digest_bytes(canonical(payload))!=spec["signature"]:
                    raise ValueError("Run manifest checksum failed")
                code=Path(__file__).read_text("utf-8").split("\ndef metadata():")[0]
                if spec["code_sha256"]!=digest_bytes(code.encode()):
                    raise ValueError("Use the source supplied with these results.")
            else:
                spec=prepare(args.profile,root,args.workers,args.seeds,args.horizon,args.trace)
                run_tasks(spec,root,args.workers)
            analyze(root,spec,not args.no_plots)
    except Timeout:
        parser.error("Another process is using this results folder.")

if __name__=="__main__":
    multiprocessing.freeze_support()
    try:
        main()
    except KeyboardInterrupt:
        print("Interrupted. Re-run the same command to resume completed episodes.",flush=True)
        raise SystemExit(130)
