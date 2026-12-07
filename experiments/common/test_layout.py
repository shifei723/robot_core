"""Regression checks for relocated entry points and cross-scenario imports."""
from pathlib import Path
import json
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


def test_legacy_entries_resolve_to_single_canonical_source():
    result = subprocess.run([sys.executable, str(ROOT/'experiments/run.py'), 'check'], capture_output=True, text=True, cwd='/tmp')
    assert result.returncode == 0, result.stdout + result.stderr


def test_help_from_new_and_old_locations_is_identical():
    old = ROOT/'navigation/HAVEN-Planner/tools/validate_geometric_pipeline.py'
    new = ROOT/'experiments/common/validate_geometric_pipeline.py'
    results = [subprocess.run([sys.executable, str(p), '--help'], cwd='/tmp', capture_output=True, text=True) for p in [old, new]]
    assert all(r.returncode == 0 for r in results)
    assert results[0].stdout == results[1].stdout
    assert 'indoor_turn_height' in results[0].stdout


def test_benchmark_algorithm_links_survive_relocation():
    # prepare_workspace.py creates relative links to the original benchmark
    # algorithm binding; layout reorganization does not silently switch planners.
    sys.path.insert(0,str(ROOT/'experiments/benchmarks'))
    import prepare_workspace
    assert prepare_workspace.CORE == ROOT
    for name in ['plan_env','plan_manage','geometric_obstacles']:
        link=prepare_workspace.WORKSPACE/'src/slash_planner'/name
        if link.is_symlink():
            assert link.exists(), str(link)


def test_dispatch_preview_does_not_start_experiment():
    result=subprocess.run([sys.executable,str(ROOT/'experiments/run.py'),'run','--dry-run','indoor','--','full','.22','output/new_run'],capture_output=True,text=True)
    assert result.returncode == 0, result.stderr
    assert 'experiments/indoor_navigation/run_indoor_full_speed.sh' in result.stdout
    assert 'full .22 output/new_run' in result.stdout
