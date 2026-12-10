"""Validate distributed simulation artifacts and predictor bank; no robot access."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]
SHOWCASE = ROOT / "docs/simulation/experiments/20261117_walk10_stop3"
VIEWER_DIR = ROOT / "tools/experiments/walking_comparison"


def verify_hash(path, expected):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    if digest.hexdigest() != expected:
        raise ValueError(f"Hash mismatch: {path.relative_to(ROOT)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    args = parser.parse_args()
    manifest = json.loads((SHOWCASE / "manifest.json").read_text())
    # The standalone viewer imports its sibling presentation module.
    # Match the replay entry point when loading it from this tools directory.
    if str(VIEWER_DIR) not in sys.path:
        sys.path.insert(0, str(VIEWER_DIR))
    spec = importlib.util.spec_from_file_location(
        "showcase_replay", VIEWER_DIR / "viewer.py")
    replay = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(replay)
    checked = {}
    def config_path(case):
        return (SHOWCASE / case['archived_config'] if 'archived_config' in case
                else ROOT / case['config'])
    for name, case in manifest["cases"].items():
        verify_hash(config_path(case), case["config_sha256"])
        _, frames, model = replay.load_case(name)
        metrics = json.loads((SHOWCASE / case["metrics"]).read_text())
        gates = metrics['gates']
        if not gates['tail_complete'] or gates['fallen'] or gates['nan_inf_count']:
            raise ValueError(f"Incomplete replay: {name}")
        checked[name] = {"frames": len(frames["time"]), "model_nq": model.nq,
                         'strict_acceptance': gates['status'],
                         'qp_fallback_count': gates['qp_fallback_count']}
    verify_hash(SHOWCASE / 'template/full_task_template.npz', manifest['template_sha256'])
    configs = [yaml.safe_load(config_path(manifest["cases"][name]).read_text())
               for name in ("D02", "D03")]
    difference = sorted(key for key in configs[0].keys() | configs[1].keys()
                        if configs[0].get(key) != configs[1].get(key))
    if difference != manifest["mpc_pair_configuration_difference"]:
        raise ValueError(f"Unexpected MPC pair configuration differences: {difference}")
    all_configs = [yaml.safe_load(config_path(manifest["cases"][name]).read_text())
                   for name in ("D01", "D02", "D03")]
    for config in all_configs:
        kp = config["arm_waist_kps"][1:6]
        kd = config["arm_waist_kds"][1:6]
        target = config["arm_waist_target"][1:6]
        if kp != [20] * 5 or kd != [1] * 5 or target != [0] * 5:
            raise ValueError("Changed fixed-joint reference settings")
    result = {"simulation_cases": checked, "mpc_pair_difference": difference}
    predictor = ROOT / "assets/g1_hardware_mpc_predictor"
    bank_manifest = json.loads((predictor / "manifest.json").read_text())
    verify_hash(predictor / "bank.npz", bank_manifest["bank_sha256"])
    result["predictor_bank_sha256"] = bank_manifest["bank_sha256"]
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
