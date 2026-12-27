"""Project ALICE storage contract. Importing this module writes nothing."""
import os
from pathlib import Path

ALICE_ROOT = Path(r"D:\MODELS STORAGE\ALICE")
CACHE_ROOT = Path(r"D:\MODELS STORAGE\ALICE\.cache")
STUDIO_VENV_PYTHON = Path(r"C:\Users\NSPIRA\Documents\Robotics_Studio\.venv\Scripts\python.exe")
STUDIO_ROOT = STUDIO_VENV_PYTHON.parents[2]
DOCS = ALICE_ROOT / "docs"
CAD = ALICE_ROOT / "cad"
PCB = ALICE_ROOT / "pcb"
FIRMWARE = ALICE_ROOT / "firmware"
RL_TRAINING = ALICE_ROOT / "rl_training"
SIMULATION = ALICE_ROOT / "simulation"
CORTEX = ALICE_ROOT / "cortex"
MCP_CONFIG = ALICE_ROOT / ".agents" / "mcp_config.json"
SKILL = Path(".agents/skills/alice-embodied-pipeline/SKILL.md")
CHECKPOINTS = CACHE_ROOT / "rl_checkpoints"
SLICER_TEMP = CACHE_ROOT / "slicer_temp"


def core_dir(shared=Path(r"D:\.platformio")):
    """Prefer an already populated package store, never create a new shared one."""
    packages = shared / "packages"
    platforms = shared / "platforms"
    if any(p.is_dir() and any(p.iterdir()) for p in (packages, platforms)):
        return shared
    return CACHE_ROOT / "platformio"


PLATFORMIO_CORE_DIR = core_dir()


def build_env():
    """Pass this copy as env= to child tools. Keep project outputs and temp on D."""
    paths = {
        "PLATFORMIO_CORE_DIR": PLATFORMIO_CORE_DIR,
        "PLATFORMIO_BUILD_DIR": CACHE_ROOT / "platformio/build",
        "PLATFORMIO_BUILD_CACHE_DIR": CACHE_ROOT / "platformio/build-cache",
        "PLATFORMIO_CACHE_DIR": CACHE_ROOT / "platformio/cache",
        "PLATFORMIO_LIBDEPS_DIR": CACHE_ROOT / "platformio/libdeps",
        "TMP": CACHE_ROOT, "TEMP": CACHE_ROOT, "TMPDIR": CACHE_ROOT,
        "PYTHONPYCACHEPREFIX": CACHE_ROOT / "python",
        "PIP_CACHE_DIR": CACHE_ROOT / "pip", "TORCH_HOME": CACHE_ROOT / "torch",
        "HF_HOME": CACHE_ROOT / "huggingface", "XDG_CACHE_HOME": CACHE_ROOT,
        "ALICE_CHECKPOINTS": CHECKPOINTS, "ALICE_SLICER_TEMP": SLICER_TEMP,
    }
    return {**os.environ, **{k: str(v) for k, v in paths.items()}}
