"""ALICE v1.1 contract tests. Live files are read only. All mutable fixtures stay on D."""
import collections
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
from alice_paths import (ALICE_ROOT as ROOT, CACHE_ROOT, STUDIO_ROOT, STUDIO_VENV_PYTHON,
                         PLATFORMIO_CORE_DIR, SKILL, MCP_CONFIG, core_dir, build_env)
import alice_stage as stage

STAGES = ("freecad", "kicad", "mujoco", "webots", "wokwi")
USER = Path.home() / ".gemini/config/mcp_config.json"
LOCAL = STUDIO_ROOT / ".agents/mcp_config.json"
CATALOG = STUDIO_ROOT / ".agents/mcp_all_servers.json"
SWITCH = STUDIO_ROOT / "Switch-Stage.ps1"
TREE = json.loads((ROOT / "docs/KINEMATIC_TREE.json").read_bytes())
BOM = json.loads((ROOT / "docs/ACTUATOR_AND_SENSOR_BOM.json").read_bytes())
SRS = (ROOT / "docs/SRS_v1_1.md").read_text(encoding="utf-8")
DIRS = {
    "docs": (), "cad": ("subassemblies", "exports", "fem"),
    "pcb": ("pelvis_power_board", "torso_expression_board", "exports", "spice"),
    "firmware": ("pelvis_spine_fw", "torso_spine_fw", "wokwi", "exports"),
    "rl_training": ("envs", "policies", "exports"),
    "simulation": ("worlds", "controllers", "protos", "exports"),
    "cortex": (), ".cache": ("platformio", "rl_checkpoints", "slicer_temp"),
    ".agents": ("skills", "skills/alice-embodied-pipeline"),
}


def snapshot(paths):
    return {p: p.read_bytes() if p.exists() else None for p in paths}


def invoke(script, name, *flags):
    return subprocess.run([shutil.which("pwsh.exe") or "powershell.exe", "-NoLogo",
                           "-NoProfile", "-NonInteractive", "-File", str(script),
                           "-Stage", name, *flags], cwd=ROOT, env=build_env(),
                          capture_output=True, timeout=35)


class Storage(unittest.TestCase):
    def test_a01_roots_and_cache(self):
        self.assertEqual(ROOT, Path(r"D:\MODELS STORAGE\ALICE"))
        self.assertEqual(ROOT.resolve(), ROOT)
        self.assertEqual(CACHE_ROOT, ROOT / ".cache")
        self.assertTrue(STUDIO_VENV_PYTHON.samefile(sys.executable))
        for parent, subs in DIRS.items():
            for child in ("", *subs):
                path = ROOT / parent / child
                self.assertTrue(path.is_dir() and path.resolve().is_relative_to(ROOT), path)
        self.assertEqual(core_dir(CACHE_ROOT / "unused-core"), CACHE_ROOT / "platformio")
        shared = Path(r"D:\.platformio")
        if (shared / "platforms/espressif32/platform.json").exists():
            self.assertEqual(PLATFORMIO_CORE_DIR, shared)
            self.assertEqual(json.loads((shared / "platforms/espressif32/platform.json")
                                        .read_bytes())["version"], "6.9.0")
        env = build_env()
        for key in ("TEMP", "TMP", "TMPDIR", "TORCH_HOME", "HF_HOME", "PIP_CACHE_DIR",
                    "PLATFORMIO_BUILD_CACHE_DIR", "PLATFORMIO_BUILD_DIR",
                    "PLATFORMIO_LIBDEPS_DIR", "ALICE_CHECKPOINTS", "ALICE_SLICER_TEMP"):
            self.assertTrue(Path(env[key]).resolve().is_relative_to(CACHE_ROOT), key)

    def test_mirror_and_private_env(self):
        self.assertEqual((ROOT / SKILL).read_bytes(), (STUDIO_ROOT / SKILL).read_bytes())
        source, dest = (p / "firmware/.env" for p in (STUDIO_ROOT, ROOT))
        if source.is_file():
            self.assertTrue(dest.is_file() and dest.read_bytes() == source.read_bytes(),
                            "Local env missing or differs from source")
        self.assertEqual((ROOT / "firmware/.env.example").read_text().strip(),
                         "WOKWI_CLI_TOKEN=wok_REPLACE_ME")
        self.assertIn(".env", (ROOT / ".gitignore").read_text().splitlines())

    def test_c_free_space_during_contract_check(self):
        before = shutil.disk_usage("C:\\").free
        stage.switch(STUDIO_ROOT, USER, ROOT, "mujoco")
        after = shutil.disk_usage("C:\\").free
        print(f"C: dry-run free bytes {before} -> {after} (system-wide)", flush=True)
        self.assertGreaterEqual(after, before, "C: free space decreased during preview")


class Contracts(unittest.TestCase):
    def test_tree_and_paths(self):
        self.assertEqual(TREE["version"], BOM["version"])
        self.assertEqual(TREE["version"], "1.1")
        joints = TREE["joints"]
        self.assertEqual(len(joints), 23)
        self.assertEqual(TREE["dof"], 23)
        groups = {"mobility": 7, "arms": 8, "neck_head": 8}
        self.assertEqual(TREE["groups"], groups)
        self.assertEqual(collections.Counter(j["group"] for j in joints), groups)
        expected = {f"{base}_{side}" for side in "LR" for base in
                    ("hip_pitch", "knee_pitch", "wheel", "shoulder_pitch",
                     "shoulder_roll", "elbow_pitch", "gripper", "antenna")}
        expected |= {"kickstand_pitch", *(f"stewart_{i}" for i in range(1, 7))}
        self.assertEqual({j["id"] for j in joints}, expected)
        links = list(TREE["fixed_links"]) + [[j["parent"], j["child"]] for j in joints]
        reached = {"pelvis"}
        while links:
            ready = [(a, b) for a, b in links if a in reached]
            self.assertTrue(ready, "Unreachable mechanism")
            for a, b in ready:
                self.assertNotIn(b, reached, "Unexpected loop or double-drive")
                links.remove([a, b])
            reached.update(b for a, b in ready)
        self.assertEqual(TREE["root"], "pelvis")
        self.assertEqual({j["child"] for j in joints if j["kind"] == "parallel_leg"},
                         {"head_plate"})
        platform = TREE["parallel_closure"]
        self.assertEqual((platform["inputs"], platform["extra_dof"]), (6, 0))
        self.assertEqual(set(platform["output_coordinates"]), {"x","y","z","roll","pitch","yaw"})
        legs = platform["legs"]
        self.assertEqual(len(legs), 6)
        for key in ("joint", "base_anchor", "platform_anchor"):
            self.assertEqual(len({leg[key] for leg in legs}), 6)
        for leg in legs:
            j = next(j for j in joints if j["id"] == leg["joint"])
            self.assertEqual([j["parent"], j["child"]], ["torso_ring", "head_plate"])
            self.assertEqual(j["meshes"], leg["chain"])
            for part in ("horn", "ball_base", "tie_rod", "ball_head", "linkage_pin"):
                self.assertIn(j["id"] + "_" + part, j["meshes"])

    def test_g1_mating_contract(self):
        g = TREE["geometry"]
        self.assertTrue(g["visible_mesh_required"])
        self.assertEqual(g["running_clearance_mm"], [0.1, 0.5])
        self.assertEqual(g["reject_gap_above_mm"], 1)
        self.assertEqual(g["common_volume_mm3"], 0)
        self.assertEqual(set(g["required_mesh_types"]), {"motor","servo horn","tie-rod",
                         "ball joint","linkage pin","kickstand","wheel"})
        seen = set()
        for j in TREE["joints"]:
            self.assertFalse(seen.intersection(j["meshes"]))
            seen.update(j["meshes"])
            self.assertIn(j["actuator"], j["meshes"])
            nodes = {j["parent"]}
            for a, b in j["mate_checks"]:
                self.assertIn(a, nodes)
                self.assertNotIn(b, nodes)
                nodes.add(b)
            self.assertEqual(nodes, {j["parent"], j["child"], *j["meshes"]})
        e = TREE["envelope"]
        self.assertEqual([e[k] for k in ("standing_mm","standing_window_mm","pod_max_mm",
                                         "mass_max_kg","arm_payload_g")],
                         [520, [500,550], 340, 5.5, [100,250]])

    def test_g2_g3_bom_behavior(self):
        boards = ["ALICE_Pelvis_Power_Locomotion", "ALICE_Torso_Expression_Manip"]
        self.assertEqual([b["id"] for b in BOM["boards"]], boards)
        self.assertEqual(BOM["boards"][0]["rate_hz"], 500)
        self.assertEqual(BOM["backbone_options"], ["CAN", "RS485"])
        self.assertEqual(BOM["servo_class"]["voltage_V"], 12.0)
        self.assertEqual(BOM["power"]["series_cells"], 4)
        self.assertEqual(BOM["power"]["input_nominal_V"], 12.8)
        self.assertEqual(BOM["power"]["pack_config"], "4S1P")
        self.assertEqual(BOM["power"]["chemistry"], "LiFePO4")
        drives = {a["id"]: a for a in BOM["actuators"]}
        self.assertEqual(len(drives), BOM["actuator_count"])
        self.assertEqual(len(drives), 23)
        self.assertEqual(sum(a["qty"] for a in BOM["actuators"]), 23)
        for j in TREE["joints"]:
            a = drives[j["actuator"]]
            self.assertEqual(a["joint"], j["id"])
            self.assertEqual(a["board"], boards[int(j["group"] != "mobility")])
        expected = {"pelvis_imu":1, "head_imu":1, "cliff_tof":None, "lidar":1,
                    "brow_rgb":2, "touch":None, "microphone":4, "eye":2,
                    "speaker":1, "gauge":1}
        self.assertEqual({p["id"]:p["qty"] for p in BOM["sensors_and_outputs"]}, expected)
        b = BOM["behaviors"]
        self.assertEqual([b[k] for k in ("hungry_start_pct", "auto_park_pct", "park_hold_W",
                                         "fold_draw_strictly_below_W", "cliff_veto_strictly_below_ms",
                                         "voice_reflex_strictly_below_ms")], [12,5,0,2,10,50])

    def test_all_five_gate_contracts(self):
        skill = (ROOT / SKILL).read_text(encoding="utf-8")
        expected = [
            dict(running_clearance_mm=[0.1,0.5], reject_gap_above_mm=1, safety_factor_min=2,
                 nozzle_mm=0.4, walls=3, infill_pct=20, mass_max_kg=5.5),
            dict(boards=2, erc_errors=0, drc_errors=0),
            dict(balance_hz=500, cliff_ms_lt=10, voice_ms_lt=50, fold_W_lt=2),
            dict(rmse_deg_max=2, peak_deg_max=5, settling_delta_ms_max=100),
            dict(managed_servers_per_target=1, heavy_gui_max=1, reference_tool_ceiling=47)]
        for i, (gate, limits) in enumerate(zip(TREE["gates"], expected, strict=True), 1):
            self.assertEqual(gate["id"], f"G{i}")
            self.assertEqual(gate["limits"], limits)
            self.assertGreaterEqual(len(gate["evidence"]), 4)
            for text in (SRS, skill):
                self.assertIn(gate["id"], text)
        for term in ("CalculiX","ngspice.dll","Wokwi","MuJoCo","Webots","ONNX","INMP441",
                     "LD19","STS3215","ESP32-S3","CAN","RS485","LiFePO4","Axial Mating"):
            self.assertIn(term, SRS)


class Staging(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(dir=CACHE_ROOT)
        self.addCleanup(tmp.cleanup)
        self.base = Path(tmp.name)
        self.studio = self.base / "sample Studio"
        self.alice = self.base / "sample ALICE"
        self.user = self.base / "user.json"
        self.local = self.studio / ".agents/mcp_config.json"
        self.config = self.alice / ".agents/mcp_config.json"
        self.catalog = self.studio / ".agents/mcp_all_servers.json"
        self.paths = [self.local, self.user, self.config]
        for folder in (self.studio, self.alice):
            (folder / ".agents").mkdir(parents=True)
            (folder / "firmware").mkdir()
            (folder / "firmware/.env").write_text("WOKWI_CLI_TOKEN=fixture-abc123\n")
        self.catalog.write_text(json.dumps({"mcpServers":{
            k:{"command":k} for k in STAGES}}))
        for i, path in enumerate(self.paths):
            path.write_text(json.dumps({"setting":i, "mcpServers":{
                "mujoco":{"command":"mj"}, "freecad":{"command":f"custom-{i}"},
                f"unrelated{i}":{"command":"fixture"}}}))
        self.before = snapshot(self.paths + [self.catalog])

    def switch(self, name="freecad", apply=True):
        return stage.switch(self.studio, self.user, self.alice, name, apply=apply)

    def test_apply_preserves_destinations_and_backups(self):
        result = self.switch()
        for i, (path, backup) in enumerate(zip(self.paths, result["backups"], strict=True)):
            self.assertEqual(Path(backup).read_bytes(), self.before[path])
            expected = json.loads(self.before[path])
            del expected["mcpServers"]["mujoco"]
            self.assertEqual(json.loads(path.read_bytes()), expected)
        self.assertEqual(self.catalog.read_bytes(), self.before[self.catalog])
        self.assertFalse(list(self.base.rglob("*.tmp")))

    def test_first_creation_and_token_guard(self):
        self.config.unlink()
        self.switch(apply=False)
        self.assertFalse(self.config.exists())
        token = self.alice / "firmware/.env"
        token.write_text("WOKWI_CLI_TOKEN=wok_REPLACE_ME\n")
        with self.assertRaises(ValueError):
            self.switch("wokwi")
        self.assertFalse(self.config.exists())
        token.write_text("WOKWI_CLI_TOKEN=fixture-abc123\n")
        result = self.switch("wokwi")
        self.assertEqual(len(result["backups"]), 2)
        self.assertEqual(json.loads(self.config.read_bytes()),
                         {"mcpServers":{"wokwi":{"command":"wokwi"}}})
        self.assertNotIn("fixture-abc123", json.dumps(result))
        self.assertTrue(all(b"fixture-abc123" not in p.read_bytes() for p in self.paths))

    def test_damaged_third_target_blocks_writes(self):
        self.config.write_bytes(b'{"mcpServers":null}')
        before = snapshot(self.paths)
        with self.assertRaises(ValueError):
            self.switch()
        self.assertEqual(snapshot(self.paths), before)
        self.assertFalse(list(self.base.rglob("*.bak")))

    def test_alias_rejected(self):
        self.config.unlink()
        self.config.hardlink_to(self.user)
        with self.assertRaises(ValueError):
            self.switch()
        self.assertFalse(list(self.base.rglob("*.bak")))

    def test_third_replace_failure_rolls_back(self):
        replace = os.replace

        def fail(src, dst):
            if dst == self.config:
                raise OSError("third write")
            replace(src, dst)

        with mock.patch.object(os, "replace", side_effect=fail):
            with self.assertRaisesRegex(OSError, "third write"):
                self.switch()
        self.assertEqual(snapshot(self.before), self.before)
        self.assertEqual(len(list(self.base.rglob("*.bak"))), 3)
        self.assertFalse(list(self.base.rglob("*.tmp")))

    def test_missing_target_removed_on_failure(self):
        self.config.unlink()
        with mock.patch.object(stage.studio, "_apply", side_effect=OSError("fixture failure")):
            with self.assertRaises(OSError):
                self.switch()
        self.assertFalse(self.config.exists())

    def test_powershell_apply_in_sandbox(self):
        # Run the same launcher with fixture paths. Never apply to real user or Studio files.
        wrapper = SWITCH.read_text(encoding="utf-8-sig")
        helper = self.base / "test_adapter.py"
        helper.write_text(
            "import sys\nfrom pathlib import Path\nfrom unittest.mock import patch\n"
            f"sys.path.insert(0, {str(ROOT)!r})\nimport alice_stage as s\n"
            f"s.STUDIO_ROOT=Path({str(self.studio)!r})\ns.ALICE_ROOT=Path({str(self.alice)!r})\n"
            f"with patch.object(Path,'home',return_value=Path({str(self.base)!r})):\n"
            "    s.main()\n", encoding="utf-8")
        user = self.base / ".gemini/config/mcp_config.json"
        user.parent.mkdir(parents=True)
        user.write_bytes(self.user.read_bytes())
        wrapper = wrapper.replace(r"Join-Path $PSScriptRoot '.venv\Scripts\python.exe'",
                                  f"'{STUDIO_VENV_PYTHON}'")
        wrapper = wrapper.replace(str(ROOT / "alice_stage.py"), str(helper))
        self.assertIn(f"$helper = '{helper}'", wrapper)
        self.assertNotIn(str(ROOT / "alice_stage.py"), wrapper)
        fixture = self.base / "Switch-Stage.ps1"
        fixture.write_text(wrapper, encoding="utf-8")
        result = invoke(fixture, "kicad", "-Apply")
        self.assertEqual(result.returncode, 0, "Sandboxed PowerShell -Apply failed")
        self.assertEqual(json.loads(result.stdout)["mode"], "apply")
        for path in (self.local, user, self.config):
            keys = set(json.loads(path.read_bytes())["mcpServers"])
            self.assertEqual(keys.intersection(STAGES), {"kicad"})

    def test_offline_adapter_blocks_apply(self):
        wrapper = SWITCH.read_text(encoding="utf-8-sig")
        missing = self.base / "missing.py"
        wrapper = wrapper.replace(str(ROOT / "alice_stage.py"), str(missing))
        self.assertIn(f"$helper = '{missing}'", wrapper)
        fixture = self.base / "offline.ps1"
        fixture.write_text(wrapper, encoding="utf-8")
        before = snapshot([LOCAL, USER, MCP_CONFIG, CATALOG])
        result = invoke(fixture, "freecad", "-Apply")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn(b"ALICE stage adapter unavailable", result.stderr)
        self.assertTrue(before == snapshot(before))

    def test_conflicting_alice_change_preserved(self):
        replace = os.replace
        concurrent = b'{"mcpServers":{"outside":{"command":"concurrent"}}}'

        def replace_then_edit(src, dst):
            replace(src, dst)
            if dst == self.user:
                self.config.write_bytes(concurrent)

        with mock.patch.object(os, "replace", side_effect=replace_then_edit):
            with self.assertRaisesRegex(OSError, "changed during staging"):
                self.switch()
        self.assertEqual(self.config.read_bytes(), concurrent)
        for path in (self.local, self.user, self.catalog):
            self.assertEqual(path.read_bytes(), self.before[path])

    def test_live_dry_runs_only(self):
        before = snapshot([LOCAL, USER, MCP_CONFIG, CATALOG])
        for name in STAGES:
            with self.subTest(stage=name):
                result = invoke(SWITCH, name)
                if name == "wokwi" and any(stage.token_status(p / "firmware/.env") != "PRESENT"
                                           for p in (ROOT, STUDIO_ROOT)):
                    self.assertNotEqual(result.returncode, 0)
                    continue
                self.assertEqual(result.returncode, 0, f"Preview failed for {name}")
                data = json.loads(result.stdout)
                self.assertEqual(data["mode"], "dry-run")
                self.assertEqual(Path(data["alice_target"]), MCP_CONFIG)
                self.assertEqual(set(data["active_keys"]), {"workspace","user","alice"})
                for keys in data["active_keys"].values():
                    self.assertEqual(set(STAGES).intersection(keys), {name})
        self.assertTrue(before == snapshot(before), "Live config changed during dry-run")

    def test_studio_regression(self):
        # The upstream suite places temporary files next to its modules.
        # Copy only the Python stage tooling to D for this isolated run.
        fixtures = self.base / "staging"
        fixtures.mkdir()
        for src in (STUDIO_ROOT / "staging").glob("*.py"):
            shutil.copyfile(src, fixtures / src.name)
        result = subprocess.run([str(STUDIO_VENV_PYTHON), "-B", "-S", "-m", "unittest",
                                 "discover", "-s", "staging", "-q"], cwd=self.base,
                                env=build_env(), capture_output=True, timeout=45)
        self.assertEqual(result.returncode, 0, "Studio regression suite failed")
        self.assertRegex(result.stderr, rb"Ran [1-9]\d* tests")
        print(result.stderr.decode().strip(), flush=True)


if __name__ == "__main__":
    before = shutil.disk_usage("C:\\").free
    result = unittest.main(verbosity=2, exit=False).result
    after = shutil.disk_usage("C:\\").free
    baseline = CACHE_ROOT / "verification/c-free-before.txt"
    print(f"C: entire suite {before} -> {after} bytes, delta {after - before:+}")
    if baseline.exists():
        change = after - int(baseline.read_text())
        print(f"C: system-wide since initialization {change:+} bytes. "
              + ("Net reduction observed." if change < 0 else "No net reduction."))
    sys.exit(0 if result.wasSuccessful() else 1)
