"""Resource-boundary and shared-budget regression tests (no robot motion)."""
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import sys
import hashlib

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import public_execution as public
import task

class PublicExecutionTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="oce-public-contract-")
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.ws = self.root / "workspaces/g1_hands/example"
        for p in (self.ws/"work", self.ws/"evidence", self.root/"skills",
                  self.root/"artifact_store", self.root/"infrastructure",
                  self.root/"robots", self.root/"tasks", self.root/"scenes"):
            p.mkdir(parents=True)
        (self.root/"infrastructure/public_env.sh").write_text("")
        (self.ws/"TASK.txt").write_text("What only")

    def command(self, env=None):
        with patch.object(public, "runtime_prefix", return_value=Path("/runtime")), \
             patch.object(public, "base_command", return_value=["bwrap"]):
            return public.controller_command(self.ws, ["python", "-c", "pass"],
                                             env or {}, root=self.root)

    def test_public_mounts_and_env(self):
        cmd = self.command({"ROS_DOMAIN_ID":"87", "SECRET_TEST":"must-not-copy"})
        self.assertNotIn("must-not-copy", cmd)
        self.assertNotIn(str(self.root/"tasks"), cmd)
        self.assertNotIn(str(self.root/"scenes"), cmd)
        for path in (self.ws, self.root/"skills", self.root/"artifact_store"):
            i = cmd.index(str(path))
            self.assertEqual(cmd[i-1], "--ro-bind")
        i = cmd.index(str(self.ws/"work"))
        self.assertEqual(cmd[i-1], "--bind")

    def test_reject_workspace_write_mount_escape(self):
        (self.ws/"work").rmdir()
        (self.ws/"work").symlink_to(self.root/"tasks")
        with self.assertRaises(ValueError):
            self.command()

    def test_reject_sdk_mount_escape(self):
        (self.ws/"sdk").symlink_to(self.root/"tasks")
        with self.assertRaises(ValueError):
            self.command()

    def test_parallel_allocation_is_derived_from_instance_manifests(self):
        for name, source, runs, sec in (("a","example",2,40),("b","example",1,20),
                                        ("c","other",9,90)):
            p = self.root/".practice_instances"/name
            p.mkdir(parents=True)
            (p/"manifest.json").write_text(json.dumps({"source_task":source,
                "practice_runs":runs,"practice_seconds":sec}))
        with patch.object(task,"ROOT",self.root):
            self.assertEqual(task.parallel_allocations("example"),{"runs":3,"seconds":60})
            self.assertEqual(task.parallel_allocations("absent"),{"runs":0,"seconds":0})

    def test_registered_resource_seed_and_offline_reuse(self):
        repo = Path(__file__).resolve().parents[2]
        spec = importlib.util.spec_from_file_location("groot_prepare_test",
                    repo/"skills/g1-decoupled-position-balance/prepare_resources.py")
        mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
        (self.ws/"skills").symlink_to(self.root/"skills")
        (self.root/"skills/robot-skill-runtime").symlink_to(repo/"skills/robot-skill-runtime")
        card = self.root/"skills/test-groot"; card.mkdir()
        content = b"verified artifact"
        sha = hashlib.sha256(content).hexdigest()
        (card/"ARTIFACTS.json").write_text(json.dumps({"artifacts":[
            {"name":"balance.onnx","version":"test","sha256":sha,
             "url":"https://example.invalid/model"}]}))
        mod.FILES={"balance.onnx":("media","model",sha)}
        a,b=self.ws/"work/a",self.ws/"work/b";a.mkdir();b.mkdir()
        (a/"balance.onnx").write_bytes(content)
        with patch.dict(os.environ,{"CAP_WORKSPACE":str(self.ws)}), \
             patch.object(mod,"urlopen",side_effect=AssertionError("network forbidden")), \
             patch("urllib.request.urlopen",side_effect=AssertionError("network forbidden")):
            self.assertEqual(mod.prepare(a,offline=True),{"balance.onnx":"reused"})
            self.assertEqual(mod.prepare(b,offline=True),{"balance.onnx":"reused"})
        self.assertEqual((b/"balance.onnx").read_bytes(),content)
        self.assertEqual((self.root/"artifact_store/sha256"/sha).read_bytes(),content)

if __name__ == "__main__":
    unittest.main()
