import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))

from quest_research_rank import rank, verify_identical_targets


def record(candidate, arm, press, split, jerk, angular_lag=40.):
    return dict(candidate=candidate,arm=arm,press=press,split=split,
                rms=dict(pos_error_mm=1.,rot_error_deg=1.),proposal_pauses_over_40ms=0,
                tcp_linear_group_lag_ms=40.,tcp_angular_group_lag_ms=angular_lag,
                tcp_jerk_mm_s3={'p95':jerk})


def test_missing_tune_or_validation_cannot_promote_candidate():
    rows = [record('current','can1',1,'tune',10.),record('current','can1',2,'tune',10.),
            record('current','can1',3,'validation',10.),
            record('incomplete-tune','can1',1,'tune',5.),record('incomplete-tune','can1',3,'validation',5.),
            record('incomplete-validation','can1',1,'tune',8.),record('incomplete-validation','can1',2,'tune',8.)]
    result = rank(rows)
    assert result['selected_on_tune']=='incomplete-validation'
    assert result['accepted_on_holdout'] is None
    cases = {case['candidate']:case for case in result['candidates']}
    assert not cases['incomplete-tune']['tune_admissible']
    assert not cases['incomplete-validation']['validation_admissible']


def test_angular_lag_is_checked_at_each_arm_without_masking_the_other():
    rows = []
    for arm in ('can1','can0'):
        rows.extend([record('current',arm,1,'tune',10.),record('current',arm,2,'validation',10.),
                     record('filter',arm,1,'tune',8.),
                     record('filter',arm,2,'validation',8.,80. if arm=='can1' else 40.)])
    result = rank(rows)
    assert result['accepted_on_holdout'] is None
    assert result['by_arm']['can0']['accepted_on_holdout']=='filter'
    assert result['by_arm']['can1']['accepted_on_holdout'] is None
    validation = result['by_arm']['can1']['candidates'][0]['clips'][-1]
    assert validation['regressions']==['additional angular lag']


def test_smaller_tail_at_the_wrong_pose_does_not_pass_validation():
    rows = [record('current','can0',1,'tune',10.),record('filter','can0',1,'tune',8.),
            record('current','can0',2,'validation',10.),record('filter','can0',2,'validation',8.)]
    window = dict(start=10,end=30)
    rows[2]['stop_metrics'] = [dict(window=window,result=dict(max_residual_mm=2.,final_position_error_mm=1.))]
    rows[3]['stop_metrics'] = [dict(window=window,result=dict(max_residual_mm=1.,final_position_error_mm=2.))]
    result = rank(rows)
    assert result['selected_on_tune']=='filter'
    assert result['accepted_on_holdout'] is None
    assert result['candidates'][0]['clips'][-1]['regressions']==['stop position error']


def test_equal_metrics_cannot_hide_a_changed_target(tmp_path):
    same = dict(sequence=25,t_ns=10,q=[0.]*7,blocked=None,proposal=True)
    rows = [dict(record(label,'can1',1,'validation',10.),log=f'{label}.jsonl',ticks=1)
            for label in ('current','proof')]
    for row in rows:
        (tmp_path/row['log']).write_text(json.dumps(same)+'\n')
    assert verify_identical_targets(rows,tmp_path)['total_control_points']==1
    (tmp_path/'proof.jsonl').write_text(json.dumps(dict(same,q=[0.]*6+[.001]))+'\n')
    with pytest.raises(ValueError,match='control point 1'):
        verify_identical_targets(rows,tmp_path)
