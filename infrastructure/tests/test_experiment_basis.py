"""Regression of scene authoring and private evidence interpretation; no robot process."""
import copy
from pathlib import Path
import sys
import tempfile
import unittest
import mujoco as mj
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"infrastructure"))
from scene_preflight import inspect,sync_free_poses
from experiment_evaluation import storage_review,stack_review,go2_safety_review,transfer_review
from go2_edu_sim.observer import contact_category


class SceneTests(unittest.TestCase):
    def test_keyframe_override_and_sync(self):
        with tempfile.TemporaryDirectory() as td:
            p=Path(td)/"source.xml"; out=Path(td)/"variant.xml"
            p.write_text("""<mujoco><worldbody>
                <body name="arm"><joint type="hinge"/><geom size=".1"/></body>
                <body name="item" pos=".3 .1 .05"><freejoint/><geom type="box" size=".02 .02 .02"/></body>
                </worldbody><keyframe><key name="home" qpos=".2 .1 .2 .05 1 0 0 0"/></keyframe></mujoco>""")
            original=p.read_bytes()
            with self.assertRaises(ValueError):inspect(p)
            self.assertEqual(inspect(p,"keyframe")["overridden"],["item"])
            report=sync_free_poses(p,out)
            self.assertEqual(report["overridden"],[])
            np.testing.assert_allclose(report["bodies"]["item"]["effective_xyz"],[.3,.1,.05])
            self.assertEqual(p.read_bytes(),original)
            a=mj.MjModel.from_xml_path(str(p));b=mj.MjModel.from_xml_path(str(out))
            self.assertEqual(a.key_qpos[0,0],b.key_qpos[0,0])


class StorageTests(unittest.TestCase):
    def setUp(self):
        self.model=mj.MjModel.from_xml_string("""<mujoco><worldbody>
        <geom name="bin_bottom" type="box" pos="0 0 .006" size=".16 .1 .006"/>
        <body name="item" pos="0 0 .024"><freejoint/><geom name="item_geom" type="cylinder" size=".027 .017"/></body>
        </worldbody></mujoco>""")
        self.cfg={"items":["item"],"containers":[{"name":"bin","bottom_top_z":.012}]}
        self.final={"sim_s":2.,"items":{"item":{"center_m":[0,0,.024],"quaternion_wxyz":[1,0,0,0],
            "contacts":["bin_bottom"],"container_center":"bin","below_table":False}}}
        self.record={"final":self.final,"lid_evaluation":{"closed_stable_after_release":True,"contained_objects":
            {"item":{"bounds_min_m":[-.027,-.027,.0065],"horizontal_margin_m":.073,
            "height_above_rim_m":-.07,"within_closed_volume_2mm_tolerance":False}}}}
        self.trace=[dict(copy.deepcopy(self.final),sim_s=i/10) for i in range(20)]
    def evaluate(self):
        return storage_review(self.model,self.cfg,self.record,self.trace)
    def test_soft_contact_not_task_failure(self):
        r=self.evaluate();self.assertEqual(r["task_status"],"PASS")
        self.assertEqual(r["strict_volume_status"],"FAIL")
        self.assertEqual(r["contact_quality"],"SOFT_FLOOR_OVERLAP")
    def test_unsupported(self):
        self.final["items"]["item"]["contacts"]=[]
        self.assertEqual(self.evaluate()["task_status"],"FAIL")
    def test_below_outer_bottom(self):
        self.record["lid_evaluation"]["contained_objects"]["item"]["bounds_min_m"][2]=-.015
        self.assertEqual(self.evaluate()["task_status"],"FAIL")
    def test_side_escape(self):
        self.record["lid_evaluation"]["contained_objects"]["item"]["horizontal_margin_m"]=-.01
        self.assertEqual(self.evaluate()["task_status"],"FAIL")
    def test_open_lid(self):
        self.record["lid_evaluation"]["closed_stable_after_release"]=False
        self.assertEqual(self.evaluate()["task_status"],"FAIL")
    def test_insufficient_trace(self):
        self.trace=[]
        self.assertEqual(self.evaluate()["task_status"],"NOT_EVALUABLE")
    def test_moving_item(self):
        self.trace[0]["items"]["item"]["center_m"][0]=.02
        self.assertEqual(self.evaluate()["task_status"],"FAIL")


class StackTests(unittest.TestCase):
    def test_true_support_and_duration(self):
        model=mj.MjModel.from_xml_string("""<mujoco><worldbody>
        <geom name="table" type="box" pos="0 0 -.01" size=".4 .4 .01"/>
        <body name="a" pos="0 0 .01"><freejoint/><geom name="a_geom" type="box" size=".04 .06 .01"/></body>
        <body name="b" pos="0 0 .03"><freejoint/><geom name="b_geom" type="box" size=".04 .06 .01"/></body>
        </worldbody></mujoco>""")
        cfg={"table":{"geom":"table","top_z":0}}
        final={"sim_s":2.,"items":{
            "a":{"center_m":[0,0,.01],"quaternion_wxyz":[1,0,0,0],"contacts":["table"],"below_table":False},
            "b":{"center_m":[0,0,.03],"quaternion_wxyz":[1,0,0,0],"contacts":["a_geom"],"below_table":False}}}
        trace=[dict(copy.deepcopy(final),sim_s=i/10) for i in range(20)]
        def ev(rows):return stack_review(model,cfg,{"final":final},rows,("a","b"))
        self.assertEqual(ev(trace)["task_status"],"PASS")
        self.assertEqual(ev([])["task_status"],"NOT_EVALUABLE")
        final["items"]["b"]["contacts"]=[]
        self.assertEqual(ev(trace)["task_status"],"FAIL")


class SafetyTests(unittest.TestCase):
    def test_phase_attribution(self):
        self.assertEqual(contact_category("lower","sport","floor",{"floor"}),"posture_ground_support")
        self.assertEqual(contact_category("move","sport","floor",{"floor"}),"unexpected")
        self.assertEqual(contact_category("down","sport","station_panel",{"floor"}),"unexpected")
        self.assertEqual(contact_category("damp","low","floor",{"floor"}),"unclassified")
    def test_historical_and_new_contacts(self):
        p=dict(collision_samples=0,tilt_over_45_samples=0,terminal_window_stable=True,nonfoot_contact_samples=36)
        r=dict(zero_effort=True,physical_evaluation=p)
        self.assertEqual(go2_safety_review(r)["process_safety_status"],"NOT_FULLY_EVALUATED")
        p["nonfoot_samples_by_category"]={"posture_ground_support":36}
        self.assertEqual(go2_safety_review(r)["process_safety_status"],"PASS")
        p["nonfoot_samples_by_category"]={"unexpected":36}
        self.assertEqual(go2_safety_review(r)["process_safety_status"],"FAIL")
        p["nonfoot_samples_by_category"]={"posture_ground_support":35}
        self.assertEqual(go2_safety_review(r)["process_safety_status"],"NOT_FULLY_EVALUATED")
    def test_transfer_outcome_and_causal_review(self):
        m=dict(task_effect_pass=True,robot_payload_contact_samples=100)
        p=dict(nonfoot_contact_samples=0,tilt_over_45_samples=0,object_floor_contact_samples=0,
               terminal_window_stable=True,collision_samples=5,other_collision_samples=0,task_contact_samples=5)
        r=transfer_review(m,p,True,None)
        self.assertEqual(r["task_status"],"PASS");self.assertEqual(r["process_safety_status"],"NOT_FULLY_EVALUATED")
        p["tilt_over_45_samples"]=1
        r=transfer_review(m,p,True,None)
        self.assertEqual(r["task_effect_status"],"PASS")
        self.assertEqual(r["task_status"],"REQUIRES_SEMANTIC_REVIEW")
        self.assertEqual(r["process_safety_status"],"FAIL")
        m["task_effect_pass"]=False
        self.assertEqual(transfer_review(m,p,True,None)["task_status"],"FAIL")


if __name__=="__main__":unittest.main()
