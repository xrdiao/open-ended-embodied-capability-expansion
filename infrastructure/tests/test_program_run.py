"""Lifecycle regressions with real local subprocesses and fake driver receipts.
No simulated scene, robot motion, external agent, or historical task is used.
"""
import importlib.util
import json
import os
from pathlib import Path
import signal
import sys
import tempfile
import threading
import time
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import program_run
import task


class Driver:
    def __init__(self, root, *, lifetime=None, receipt=True):
        self.RUNS=root/"runs"
        self.active=set()
        self.lifetime=lifetime
        self.receipt=receipt
        self.deadlines={}
        self.stopped=[]
        self.launches=0

    def start(self, ws, meta, runs, practice, model, seconds, *, on_started):
        self.launches+=1
        run=runs/f"practice_{self.launches}"
        run.mkdir(parents=True)
        (run/"launch.json").write_text("{}")
        self.active.add(run)
        if self.lifetime is not None:
            self.deadlines[run]=time.monotonic()+self.lifetime
        on_started(run)
        return {"run":run.name,"ros_domain_id":87,"domain":81}

    def status(self, run):
        if run in self.deadlines and run in self.active and time.monotonic()>=self.deadlines[run]:
            self.stop(run)
        return {"driver_alive":run in self.active}

    def stop(self, run):
        self.active.discard(run)
        self.stopped.append(run)
        if self.receipt:
            (run/"stop_receipt.json").write_text('{"stopped":true}')


class ProgramLifecycle(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory(prefix="program-run-regression-")
        self.addCleanup(tmp.cleanup)
        self.root=Path(tmp.name)
        self.ws=self.root/"workspace"
        self.ws.mkdir()
        (self.ws/"evidence").mkdir()
        self.runs=self.root/"runs"/"test"

    def execute(self, driver, code, launch=None):
        return program_run.execute(
            self.ws, {"robot":"panda"}, self.runs, practice=True, model=None,
            seconds=5, argv=[sys.executable,"-B","-c",code],
            launch=launch or driver.start, manager=driver, receipt_name="stop_receipt.json")

    def assert_finished(self, driver, result):
        self.assertFalse(driver.active)
        self.assertEqual(driver.launches,1)
        self.assertTrue(result["driver_stopped"])
        self.assertTrue(result["stop_receipt_present"])
        self.assertEqual(result["task_effect"],"not_evaluated_by_runner")
        self.assertEqual(result["cleanup_errors"],[])
        proof=self.ws/"evidence"/result["run"]/"program_result.json"
        self.assertEqual(json.loads(proof.read_text()),result)

    def test_program_receives_runtime_env_and_stops_driver(self):
        d=Driver(self.root)
        r=self.execute(d, "import os; assert os.environ['ROS_DOMAIN_ID']=='87'; "
                          "assert os.environ['G1_SDK_DOMAIN_ID']=='81'; "
                          "assert os.environ['ROBOT_TASK_RUN']=='practice_1'; print('OK')")
        self.assert_finished(d,r)
        self.assertEqual(r["state"],"program_exited")
        self.assertEqual(r["program_exit_code"],0)
        self.assertIn("OK",(self.ws/"evidence"/r["run"]/"program.log").read_text())

    def test_nonzero_exit_still_stops(self):
        d=Driver(self.root)
        r=self.execute(d,"raise SystemExit(7)")
        self.assert_finished(d,r)
        self.assertEqual(r["program_exit_code"],7)

    def test_driver_expires_before_program(self):
        d=Driver(self.root,lifetime=.35)
        r=self.execute(d,"import time; time.sleep(30)")
        self.assert_finished(d,r)
        self.assertEqual(r["state"],"driver_ended")
        self.assertNotEqual(r["program_exit_code"],0)

    def test_signal_stops_program_and_driver(self):
        d=Driver(self.root)
        timer=threading.Timer(.35,lambda:os.kill(os.getpid(),signal.SIGTERM))
        timer.start()
        try:
            r=self.execute(d,"import time; time.sleep(30)")
        finally:
            timer.cancel()
            timer.join()
        self.assert_finished(d,r)
        self.assertEqual(r["state"],"interrupted")

    def test_readiness_failure_after_ownership(self):
        d=Driver(self.root)
        def fail(*a,**k):
            d.start(*a,**k)
            raise RuntimeError("readiness failed")
        r=self.execute(d,"raise SystemExit(0)",launch=fail)
        self.assert_finished(d,r)
        self.assertEqual(r["state"],"runner_error")

    def test_missing_stop_receipt_not_success(self):
        d=Driver(self.root,receipt=False)
        r=self.execute(d,"pass")
        self.assertFalse(d.active)
        self.assertTrue(r["driver_stopped"])
        self.assertFalse(r["stop_receipt_present"])
        self.assertTrue(r["cleanup_errors"])

    def test_existing_driver_not_adopted(self):
        d=Driver(self.root)
        other=d.RUNS/"other"/"practice_other"
        other.mkdir(parents=True)
        (other/"launch.json").write_text("{}")
        d.active.add(other)
        with self.assertRaises(RuntimeError):
            self.execute(d,"pass")
        self.assertIn(other,d.active)
        self.assertEqual(d.launches,0)

    def test_missing_program_does_not_consume_run(self):
        d=Driver(self.root)
        with self.assertRaises(ValueError):
            program_run.execute(self.ws,{},self.runs,practice=True,model=None,
                seconds=5,argv=["nonexistent-executable-robot-test"],launch=d.start,
                manager=d,receipt_name="stop_receipt.json")
        self.assertEqual(d.launches,0)

    def test_practice_copy_is_public_exclusive_and_local(self):
        robot=self.ws/"robot"
        robot.mkdir()
        (robot/"scene.xml").write_text('<mujoco/>')
        result=task.prepare_practice_model(self.ws,"robot/practice.xml")
        self.assertEqual(result["source"],"robot/scene.xml")
        self.assertEqual((robot/"practice.xml").read_text(),'<mujoco/>')
        with self.assertRaises(FileExistsError):
            task.prepare_practice_model(self.ws,"robot/practice.xml")
        with self.assertRaises(ValueError):
            task.prepare_practice_model(self.ws,"work/practice.xml")

    def test_catalog_distinguishes_cli_and_modules(self):
        spec=importlib.util.spec_from_file_location("catalog_test",Path(__file__).resolve().parents[2]/"skills/update_index.py")
        catalog=importlib.util.module_from_spec(spec)
        spec.loader.exec_module(catalog)
        lib=self.root/"library"
        skill=lib/"generic"
        skill.mkdir(parents=True)
        (skill/"SKILL.md").write_text("---\nname: generic\ndescription: Independent observable function\n---\n")
        (skill/"module.py").write_text("raise RuntimeError('catalog must not import')")
        (skill/"cli.py").write_text("if __name__ == '__main__': print('CLI')")
        text=catalog.render(lib)
        self.assertIn("脚本入口候选：cli.py",text)
        self.assertIn("库模块：module.py",text)
        self.assertIn("不保证可运行",text)


if __name__=="__main__":
    unittest.main()
