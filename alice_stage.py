"""Three-destination adapter for Robotics_Studio. Only an explicit --apply writes."""
import argparse
import json
from pathlib import Path
import sys

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parent))
from alice_paths import ALICE_ROOT, STUDIO_ROOT

sys.path.insert(0, str(STUDIO_ROOT))
from staging import switch_stage as studio
from staging.single_server import MANAGED_KEYS, catalog_keys, plan_single_server
from staging.wokwi import token_status


def checked_config(path, catalog, peers, *, optional=False):
    if path.is_symlink() or path.parent.is_symlink() or path.parent.is_junction():
        raise ValueError("Linked MCP destination rejected")
    if optional and not path.exists() and path.parent.is_dir():
        return None
    if not path.is_file() or path.samefile(catalog) or any(path.samefile(p) for p in peers):
        raise ValueError("Expected distinct regular MCP configs separate from the catalog")
    return path.read_bytes()


def plan_alice(root, user, alice, stage):
    """Use Studio's planner and profile checks, never copy unrelated entries."""
    summary = studio.switch(root, user, stage)
    if stage == "wokwi":
        env = alice / "firmware/.env"
        if token_status(env) != "PRESENT" or "wok_replace_me" in env.read_text(
                encoding="utf-8-sig").casefold():
            raise ValueError("ALICE needs a non-placeholder WOKWI_CLI_TOKEN")
    catalog = root / ".agents/mcp_all_servers.json"
    raw = catalog.read_text(encoding="utf-8-sig")
    managed = catalog_keys(raw)
    targets = {"workspace": root / ".agents/mcp_config.json",
               "user": user, "alice": alice / ".agents/mcp_config.json"}
    originals, outputs = {}, {}
    for label, path in targets.items():
        before = checked_config(path, catalog, originals, optional=label == "alice")
        current = before.decode("utf-8-sig") if before is not None else '{"mcpServers":{}}'
        plan = plan_single_server(raw, managed, stage, current_json=current)
        if before is not None:
            originals[path] = before
        outputs[path] = (json.dumps(plan.config, indent=2) + "\n").encode("utf-8")
        keys = list(plan.config["mcpServers"])
        if label != "alice" and keys != summary["active_keys"][label]:
            raise OSError("Concurrent stage change")
        summary["active_keys"][label] = keys
        if label == "alice":
            profile = {"webots": ("WEBOTS_MCP_PROFILE", "minimal"),
                       "kicad": ("KICAD_MCP_TOOLBOXES", "core,drc")}.get(stage)
            if profile:
                env = plan.config["mcpServers"][stage].get("env")
                if not isinstance(env, dict) or env.get(profile[0]) != profile[1]:
                    summary["warnings"].append(f"alice: check {profile[0]} against reference profile")
    summary["alice_target"] = str(targets["alice"])
    return summary, originals, outputs


def switch(root, user, alice, stage, *, apply=False):
    summary, originals, outputs = plan_alice(root, user, alice, stage)
    if not apply:
        return summary
    config = alice / ".agents/mcp_config.json"
    # Studio backs up all existing targets and rolls them back in reverse order.
    # A missing third file has no predecessor. Create exclusively and undo on failure.
    fresh = config not in originals
    if fresh:
        created = outputs.pop(config)
        studio._write_new(config, created)
    try:
        backups = studio._apply(originals, outputs)
    except (OSError, KeyboardInterrupt):
        if fresh and config.exists():
            if not config.is_symlink() and config.read_bytes() == created:
                config.unlink()
        raise
    summary.update(mode="apply", backups=[str(p) for p in backups.values()])
    return summary


def main():
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("--stage", required=True, choices=MANAGED_KEYS)
    parser.add_argument("--apply", action="store_true")
    args = parser.parse_args()
    try:
        user = Path.home() / ".gemini/config/mcp_config.json"
        result = switch(STUDIO_ROOT, user, ALICE_ROOT, args.stage, apply=args.apply)
    except (UnicodeError, OSError):
        parser.exit(1, "Stage I/O failed. Check the three destinations and stage backups.\n")
    except ValueError as exc:
        parser.exit(1, f"Stage rejected: {exc}\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
