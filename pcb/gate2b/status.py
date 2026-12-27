"""Compatibility entry point. Check the paired Gate 2 release without overwriting it."""
from pathlib import Path
import subprocess
subprocess.run(["powershell.exe","-NoProfile","-File",str(Path(__file__).resolve().parents[1]/"build_gate2final.ps1"),"-VerifyOnly"],check=True)
