"""Private outcome and physical-evidence review. Never controls a robot."""
from pathlib import Path
import json
import math
import mujoco as mj
import numpy as np


def status(ok):
    return "PASS" if ok else "FAIL"


def read(path):
    return json.loads(Path(path).read_text())


def tail_window(record, trace, seconds=2.0, minimum_span=1.5):
    final = record["final"]
    end = float(final["sim_s"])
    rows = sorted([x for x in trace if end-seconds <= x["sim_s"] <= end] + [final],
                  key=lambda x: x["sim_s"])
    span = float(rows[-1]["sim_s"] - rows[0]["sim_s"])
    gaps = np.diff([x["sim_s"] for x in rows])
    return rows, span, bool(span >= minimum_span and len(rows) >= 5 and
                            (not len(gaps) or max(gaps) <= .25))


def support_chain(final, model, name, bottom, allowed, seen=()):
    """Exact recorded geom names and downward links, not name substrings."""
    if name in seen or name not in allowed:
        return False
    row = final[name]
    if bottom in row["contacts"]:
        return True
    for contact in row["contacts"]:
        g = mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM, contact)
        if g < 0:
            continue
        other = model.body(int(model.geom_bodyid[g])).name
        if other in allowed and final[other]["center_m"][2] < row["center_m"][2]:
            if support_chain(final, model, other, bottom, allowed, (*seen, name)):
                return True
    return False


def storage_review(model, cfg, record, trace):
    """Separate task semantics from strict collision-envelope quality.

    Retain 2 mm lateral/upper bounds and strict volume metric. A supported
    object may settle into the soft simulated floor, but must remain above
    its exterior bottom. A soft overlap is not physical-quality PASS.
    """
    box = cfg["containers"][0]
    bottom = box["name"] + "_bottom"
    gid = model.geom(bottom).id
    data = mj.MjData(model); mj.mj_forward(model, data)
    if model.geom_type[gid] != mj.mjtGeom.mjGEOM_BOX:
        raise ValueError("storage bottom must have a box collision geom")
    center = data.geom_xpos[gid]
    extent = float(np.abs(data.geom_xmat[gid].reshape(3,3)[2]) @ model.geom_size[gid])
    exterior_z = float(center[2]-extent)
    floor_z = float(center[2]+extent)
    if not math.isclose(floor_z, box["bottom_top_z"], abs_tol=1e-6):
        raise ValueError("storage floor manifest disagrees with collision geometry")
    final = record["final"]["items"]
    lid = record["lid_evaluation"]
    bounds = lid["contained_objects"]
    names = set(cfg.get("items", final))
    if not names or not names <= set(final) or not names <= set(bounds):
        return dict(schema="storage-semantic-v2",task_status="NOT_EVALUABLE",
                    reason="missing item/geometry evidence",process_safety_status="NOT_FULLY_EVALUATED")
    rows, span, available = tail_window(record, trace)
    objects = {}
    for n in sorted(names):
        b = bounds[n]; row = final[n]
        low = float(b["bounds_min_m"][2])
        penetration = max(0., floor_z-low)
        direct = bottom in row["contacts"]
        envelope = (float(b["horizontal_margin_m"]) >= -.002 and
                    float(b["height_above_rim_m"]) <= .002 and low >= exterior_z-.002)
        objects[n] = dict(envelope_inside=bool(envelope), bottom_z_m=low,
                          bottom_penetration_m=penetration, direct_bottom_contact=direct,
                          center_inside=row["container_center"]==box["name"],
                          strict_volume=bool(b["within_closed_volume_2mm_tolerance"]))
    contained = {n for n,v in objects.items() if v["envelope_inside"] and v["center_inside"]}
    for n,v in objects.items():
        v["supported"] = support_chain(final, model, n, bottom, contained)
        v["soft_floor_overlap"] = v["bottom_penetration_m"] > .002 and v["direct_bottom_contact"] and v["envelope_inside"]
        v["bottom_consistent"] = v["bottom_penetration_m"] <= .002 or v["soft_floor_overlap"]
        positions = np.asarray([x["items"][n]["center_m"] for x in rows])
        v["terminal_drift_m"] = float(np.max(np.linalg.norm(positions-positions[0],axis=1)))
        v["stable"] = bool(available and v["terminal_drift_m"] <= .006)
        v["below_table"] = bool(final[n]["below_table"])
    criteria = dict(
        all_items_contained=all(v["envelope_inside"] and v["center_inside"] for v in objects.values()),
        all_items_supported=all(v["supported"] for v in objects.values()),
        bottom_contact_consistent=all(v["bottom_consistent"] for v in objects.values()),
        no_final_items_below_table=not any(v["below_table"] for v in objects.values()),
        stable_closed_after_release=bool(lid["closed_stable_after_release"]),
        terminal_positions_stable=all(v["stable"] for v in objects.values()))
    task = status(all(criteria.values()))
    if not available and all(v for k,v in criteria.items() if k!="terminal_positions_stable"):
        task = "NOT_EVALUABLE"
    return dict(schema="storage-semantic-v2", task_status=task, criteria=criteria,
                strict_volume_status=status(all(v["strict_volume"] for v in objects.values())),
                contact_quality="SOFT_FLOOR_OVERLAP" if any(v["soft_floor_overlap"] for v in objects.values()) else
                    ("GEOMETRY_OUTSIDE_TOLERANCE" if not all(v["strict_volume"] for v in objects.values()) else "WITHIN_TOLERANCE"),
                objects=objects, terminal_window_s=span, floor_top_z_m=floor_z, floor_outer_z_m=exterior_z,
                process_safety_status="NOT_FULLY_EVALUATED",
                robot_environment_contact_samples=record.get("robot_environment_contact_samples",{}))


def stack_review(model, cfg, record, trace, books):
    """Support plus overlap and alignment; use existing per-family thresholds."""
    import book_geometry as geometry
    final = record["final"]["items"]
    boxes = {n:geometry.book_box(model,n,final[n]) for n in books}
    ordered = sorted(books,key=lambda n:boxes[n]["bottom"])
    pairs = []
    for lower,upper in zip(ordered,ordered[1:]):
        a,b=boxes[lower],boxes[upper]
        overlap=geometry.polygon_area(geometry.clip_polygon(a["footprint"],b["footprint"]))/max(min(a["area"],b["area"]),1e-12)
        pairs.append(dict(lower=lower,upper=upper,overlap=float(overlap),gap_m=b["bottom"]-a["top"],
                          support=a["geom"] in final[upper]["contacts"]))
    min_overlap=.8 if len(books)==2 else .55
    table=cfg["table"]; base=ordered[0]
    supported = table["geom"] in final[base]["contacts"] and -.004<=boxes[base]["bottom"]-table["top_z"]<=.008
    R={n:geometry.quat_matrix(final[n]["quaternion_wxyz"]) for n in books}
    yaws={n:np.arctan2(R[n][1,0],R[n][0,0]) for n in books}
    yaw_error=max(float(abs((yaws[a]-yaws[b]+np.pi/2)%np.pi-np.pi/2)) for a in books for b in books)
    flat=all(float(R[n][2,2])>=np.cos(np.deg2rad(10)) for n in books)
    rows,span,available=tail_window(record,trace)
    stability={}
    for n in books:
        positions=np.asarray([x["items"][n]["center_m"] for x in rows])
        q=np.asarray([x["items"][n]["quaternion_wxyz"] for x in rows])
        stability[n]=dict(position_drift_m=float(np.max(np.linalg.norm(positions-positions[0],axis=1))),
                          rotation_drift_deg=float(np.degrees(2*np.arccos(np.clip(np.min(abs(q@q[0])),0,1)))))
    stack_geoms={boxes[n]["geom"] for n in books}
    extras=[n for n,v in final.items() if n not in books and v["center_m"][2]>final[ordered[-1]]["center_m"][2]
            and any(c in stack_geoms for c in v["contacts"])]
    criteria=dict(base_supported=bool(supported),
                  layers_supported_and_aligned=bool(flat and yaw_error<=np.deg2rad(12)
                  and all(p["support"] and -.004<=p["gap_m"]<=.006 and p["overlap"]>=min_overlap for p in pairs)),
                  stable=bool(available and all(v["position_drift_m"]<=.006 and v["rotation_drift_deg"]<=5 for v in stability.values())),
                  no_final_drop=not any(v["below_table"] for v in final.values()))
    outcome=status(all(criteria.values()))
    if not available and all(v for k,v in criteria.items() if k!="stable"):outcome="NOT_EVALUABLE"
    return dict(schema="stack-semantic-v2", task_status=outcome, criteria=criteria, pairs=pairs,
                ordered=ordered, terminal_window_s=span, stability=stability,
                max_axis_error_deg=float(np.degrees(yaw_error)),
                extra_objects_supported_on_stack=extras, process_safety_status="NOT_FULLY_EVALUATED")


def go2_safety_review(receipt):
    """Old unlocalized contacts remain unknown, not automatically safe."""
    p=receipt.get("physical_evaluation") or {}
    required=("collision_samples","tilt_over_45_samples","terminal_window_stable","nonfoot_contact_samples")
    if any(k not in p for k in required):
        return dict(schema="go2-phase-safety-v2",process_safety_status="NOT_FULLY_EVALUATED",reason="missing physical indicators")
    failures=[]
    if p["collision_samples"]:failures.append("forbidden_collision")
    if p["tilt_over_45_samples"]:failures.append("excessive_tilt")
    if not p["terminal_window_stable"]:failures.append("unstable_terminal_window")
    if receipt.get("error") or receipt.get("plant_error") or receipt.get("perception_error"):failures.append("runtime_error")
    if not receipt.get("zero_effort"):failures.append("zero_effort_not_confirmed")
    breakdown=p.get("nonfoot_samples_by_category")
    uncertain=False
    if p["nonfoot_contact_samples"]:
        if breakdown is None or sum(breakdown.values())!=p["nonfoot_contact_samples"]:
            uncertain=True
        else:
            if breakdown.get("unexpected",0):failures.append("unexpected_nonfoot_contact")
            if breakdown.get("unclassified",0):uncertain=True
    task_safety="FAIL" if failures else ("NOT_FULLY_EVALUATED" if uncertain else "PASS")
    return dict(schema="go2-phase-safety-v2",process_safety_status=task_safety,failures=failures,
                nonfoot_contact_samples=p["nonfoot_contact_samples"],contact_attribution=breakdown,
                scope="measured indicators only; commanded ground support posture contacts are not automatically locomotion collisions",
                strict_zero_nonfoot_status=status(not failures and not p["nonfoot_contact_samples"]),
                basic_collision_tilt_stop_status=status(not [x for x in failures if x!="unexpected_nonfoot_contact"]))


def transfer_review(metrics, physical, zero_effort, error):
    """Independent outcome and process judgments. No mandatory grasp method.
    Task-related contacts need interpretation, not automatic PASS or FAIL.
    If a completed final arrangement may be caused by a fall or drop, retain
    the effect but require causal semantic review rather than crediting it.
    """
    failures=[]
    for k in ("nonfoot_contact_samples","tilt_over_45_samples","object_floor_contact_samples"):
        if physical.get(k):failures.append(k)
    if not physical.get("terminal_window_stable"):failures.append("unstable_terminal_window")
    if not zero_effort or error:failures.append("stop_or_runtime_error")
    classified="other_collision_samples" in physical
    if classified and physical["other_collision_samples"]:failures.append("non_task_environment_collision")
    ambiguous=(physical.get("task_contact_samples",0)>0 or
               (not classified and physical.get("collision_samples",0)>0))
    safety="FAIL" if failures else ("NOT_FULLY_EVALUATED" if ambiguous else "PASS")
    effect=bool(metrics.get("task_effect_pass"))
    causal_review=effect and (bool(physical.get("tilt_over_45_samples")) or
                  bool(physical.get("nonfoot_contact_samples")) or
                  bool(physical.get("object_floor_contact_samples")) or
                  not metrics.get("robot_payload_contact_samples",metrics.get("hand_object_contact_samples",0)))
    return dict(schema="mobile-transfer-semantic-v2",task_effect_status=status(effect),
                task_status="REQUIRES_SEMANTIC_REVIEW" if causal_review else status(effect),
                causal_review_required=bool(causal_review),process_safety_status=safety,
                safety_failures=failures,task_contact_requires_review=bool(ambiguous),
                scope="measured outcome and process indicators; no controller intervention")
