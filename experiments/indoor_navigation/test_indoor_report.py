# Resolve shared experiment helpers from both canonical and legacy entry points.
import sys as _experiment_sys
from pathlib import Path as _ExperimentPath
_experiment_sys.path.insert(0, str(_ExperimentPath(__file__).resolve().parents[1] / "common"))
from experiment_paths import ROOT as EXPERIMENT_CORE_ROOT, PLANNER_ROOT, configure_imports
configure_imports()

import gzip
import json
from report_multi_encounter import truth_is_moving,load_trace
from indoor_scenario import indoor_actors


def test_accelerating_waypoint_actors_keep_correct_motion_interval():
    spec=indoor_actors(.22,'dual_crossing')[0]
    summary={'multi_onsets':{'truth_0':{'t':2.}},'multi_specs':[spec],
             'actor_motion':{'acceleration':.4,'corner_pause':.25}}
    assert not truth_is_moving(summary,'truth_0',1.)
    assert not truth_is_moving(summary,'truth_0',2.)
    assert truth_is_moving(summary,'truth_0',2.1)
    # Deceleration still occurs after L/vmax; old constant-speed test lost it.
    assert truth_is_moving(summary,'truth_0',2.+8.8)
    assert not truth_is_moving(summary,'truth_0',2.+10.)


def test_report_loads_lossless_compressed_trace(tmp_path):
    value={'poses':[{'t':1.}], 'tracks':[]}
    with gzip.open(tmp_path/'trace.json.gz','wt') as f:json.dump(value,f)
    assert load_trace(tmp_path)==value
