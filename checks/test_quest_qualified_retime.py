import hashlib
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))

import quest_qualified_retime
from quest_qualified_retime import (PERIOD, band_jerk_ratios, bandlimited_clock_jerk, fixed_phase_source,
                                    jerk_band_filters, repeated_terminal_ticks, tracking_edge_taper,
                                    tracking_peak_correction, warp)
from quest_swept_motion import wrist_position_error_floor


def test_local_clock_compresses_middle_and_keeps_terminal_cadence():
    source = np.arange(501) * PERIOD
    retimed = warp(source, np.full(len(source), .60), .9, .2, 2., fixed_prefix_s=3.)
    assert len(retimed) < len(source)
    assert np.all(np.diff(retimed) > 0.)
    np.testing.assert_allclose(retimed[:151], source[:151], atol=1e-12)
    np.testing.assert_allclose(retimed[-101:], source[-101:], atol=1e-12)


def test_only_contiguous_terminal_points_with_same_move_j_fields_are_coalesced():
    q = np.zeros((6, 7))
    q[:, 5] = np.deg2rad([0., .99960, .99940, .99960, 1.00040, 1.])
    assert repeated_terminal_ticks(q) == 2
    q[-2, 6] = np.deg2rad(.00051)
    assert repeated_terminal_ticks(q) == 0


def test_retime_smoothing_source_preserves_the_certified_entry_and_phase(tmp_path):
    certification = tmp_path/'qualification.json'
    certification.write_text('{}')
    source = tmp_path/'smoothed.json'
    q = np.zeros((21,7))
    phase = np.arange(20)*PERIOD
    practice = q.copy()
    practice[9:13,0] = .003
    plan = dict(channel='can1',q_rad=q.tolist())
    record = dict(method='fixed-phase-smoothing',channel='can1',q_rad=practice.tolist(),
                  original_qualification=str(tmp_path),original_qualification_sha256=hashlib.sha256(b'{}').hexdigest(),
                  action_start_tick=1,period_s=PERIOD,input_phase_s=phase.tolist())
    source.write_text(json.dumps(record))
    np.testing.assert_array_equal(fixed_phase_source(source,tmp_path,plan,1,phase),practice[1:])
    record['input_phase_s'][11] += .001
    source.write_text(json.dumps(record))
    with pytest.raises(ValueError,match='fixed phases'):
        fixed_phase_source(source,tmp_path,plan,1,phase)


def test_physical_clock_comparison_keeps_low_frequency_jerk_when_sampling_multiple_bands():
    t = np.arange(1001)*PERIOD

    def motion(frequency):
        angle = .1*np.sin(2*np.pi*frequency*t)
        joints = np.zeros((len(t),7))
        joints[:,0] = angle
        tcp = np.tile(np.eye(4),(len(t),1,1))
        tcp[:,:3,:3] = Rotation.from_rotvec(angle[:,None]*np.array([0.,0.,1.])).as_matrix()
        tcp[:,0,3] = angle
        return joints,tcp

    filters = jerk_band_filters()
    original,curves = bandlimited_clock_jerk(*motion(.5),filters)
    faster,_ = bandlimited_clock_jerk(*motion(1.),filters)
    assert curves.shape == (3,len(t),3)
    ratios = band_jerk_ratios(faster,original)
    np.testing.assert_allclose(ratios[2],[8.,8.,8.],rtol=.06)
    np.testing.assert_allclose(ratios[8],[8.,8.,8.],rtol=.06)


def test_wrist_floor_allows_the_rotation_chord_without_releasing_other_directions():
    reference = np.tile(np.eye(4),(2,1,1))
    reference[0,0,3] = .020
    reference[1,2,3] = -.031
    limits = dict(horizontal=10.,down=10.,up=10.)
    floor = wrist_position_error_floor(reference,np.eye(4),np.array([[0.,.1,0.]]),
                                       np.array([0.,0.,1.]),limits,np.array([0.,.1]))
    np.testing.assert_allclose(floor[0],[0.,10.,0.])
    np.testing.assert_allclose(floor[1],[21.-200.*np.sin(.05),0.,0.])


def test_peak_position_correction_ignores_small_errors_and_requests_no_rotation(monkeypatch):
    jacobian = np.eye(6,7)*.1
    model = SimpleNamespace(model=None,data=None,frame=0,pin=SimpleNamespace(
        computeFrameJacobian=lambda *args: jacobian,
        ReferenceFrame=SimpleNamespace(LOCAL_WORLD_ALIGNED=0)))
    q = np.zeros((2,7))
    monkeypatch.setattr(quest_qualified_retime,'phase_poses',lambda *args:np.tile(np.eye(4),(len(q),1,1)))
    change = tracking_peak_correction(model,q,np.array([[.003,0.,0.],[.008,0.,0.]]),3.5)
    np.testing.assert_array_equal(change[0],np.zeros(7))
    assert change[1,0]>0.
    np.testing.assert_array_equal(change[1,1:],np.zeros(6))
    locked = np.array([True,False,False,False,False,False,False])
    np.testing.assert_array_equal(tracking_peak_correction(model,q,np.array([[.003,0.,0.],[.008,0.,0.]]),3.5,
                                                          locked_axes=locked),np.zeros_like(q))


def test_peak_correction_taper_preserves_endpoint_samples_and_eases_into_motion():
    taper = tracking_edge_taper(100,.60)
    np.testing.assert_array_equal(taper,taper[::-1])
    np.testing.assert_array_equal(taper[:4],np.zeros(4))
    np.testing.assert_array_equal(taper[-4:],np.zeros(4))
    assert 0.<taper[4]<.001
    assert taper[50]==1.
