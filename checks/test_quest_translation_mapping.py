from pathlib import Path
import json
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from nero_safe_teleop import ClutchReference,Model,load_site_rotation,translation_signs
from quest_calibrate import installed_mounts
from quest_heading import ForwardStroke, RoomHeading, read_heading, save_heading, stroke_basis
from quest_stance import head_relative_grip


@pytest.mark.parametrize('channel',['can1','can0'])
@pytest.mark.parametrize('rotate',[False,True])
def test_walking_turning_and_tilting_with_both_buttons_down(channel,rotate,tmp_path):
    # Calibration includes the downward tilt and off-centre mounting of a neck-worn Quest.
    neutral=np.eye(4)
    neutral[:3,:3]=Rotation.from_euler('xyz',[38,9,-14],degrees=True).as_matrix()
    neutral[:3,3]=[.3,1.35,-.2]
    start=np.array([[-.17,1.,-.5],[.17,1.,-.5]])
    end=start.copy()
    end[1,2]-=.15
    cache=tmp_path/'heading.json'
    save_heading(cache,('a'*32,3),(start,end),True,head_rotation=neutral[:3,:3])
    heading=RoomHeading(load_site_rotation(channel),cache=cache)
    heading.select(('b'*32,0,'c'*32))
    side='l' if channel=='can1' else 'r'
    grip=np.eye(4)
    grip[:3,3]=start[0 if side=='l' else 1]
    poses={'head':neutral,side:grip}
    assert heading.align(poses,{},1.) is None
    tcp=Model().pose(np.zeros(7))
    ref=ClutchReference(head_relative_grip(poses,side),tcp,heading.basis,rotate,heading.translation_basis)
    original_hand=head_relative_grip(poses,side)
    for angle in (2,35,90,175,-135):
        body=np.eye(4)
        body[:3,:3]=Rotation.from_euler('xyz',[angle/5,angle,-angle/8],degrees=True).as_matrix()
        body[:3,3]=[1.,-.35,.75]
        head=body@neutral
        stationary=head_relative_grip({'head':head,side:body@grip},side)
        np.testing.assert_allclose(stationary,original_hand,atol=1e-12)
        goal,_=ref.targets(stationary)
        np.testing.assert_allclose(goal.homogeneous,tcp.homogeneous,atol=1e-12)
        hand=grip.copy()
        hand[2,3]-=.08
        hand[:3,:3]=Rotation.from_euler('x',18,degrees=True).as_matrix()
        goal,_=ref.targets(head_relative_grip({'head':head,side:body@hand},side))
        np.testing.assert_allclose(installed_mounts()[channel][:3,:3]@(goal.translation-tcp.translation),
                                   [-.08,0,0],atol=1e-10)
        q=load_site_rotation(channel)
        expected=q@hand[:3,:3]@q.T@tcp.rotation if rotate else tcp.rotation
        np.testing.assert_allclose(goal.rotation,expected,atol=1e-10)


@pytest.mark.parametrize('channel',['can0','can1'])
@pytest.mark.parametrize('yaw',[0,73,-128])
@pytest.mark.parametrize('rotate',[False,True])
def test_installed_horizontal_mapping_and_wrist_remain_independent(channel,yaw,rotate,tmp_path):
    room=Rotation.from_euler('y',yaw,degrees=True).as_matrix()
    left,right=np.eye(4),np.eye(4)
    right[:3,3]=room[:,0]*.32
    heading=RoomHeading(load_site_rotation(channel),translation_signs(),tmp_path/'heading.json')
    heading.select(('a'*32,0))
    poses={'l':left.copy(),'r':right.copy(),'head':np.eye(4)}
    heading.align(poses,{},1.)
    for i in range(1,51):
        poses['r'][:3,3]=right[:3,3]-room[:,2]*.15*np.clip((i-1)/25,0,1)
        heading.align(poses,{'B':i<50},1.+i*.02)
    assert heading.source=='forward_stroke'
    tcp=Model().pose(np.zeros(7))
    anchor=left if channel=='can1' else right
    ref=ClutchReference(anchor,tcp,heading.basis,rotate,heading.translation_basis)
    mount=installed_mounts()[channel][:3,:3]
    # Facing the column, operator right is stand +Y, up is +Z and back is +X.
    expected=np.array([[0.,0.,1.],[1.,0.,0.],[0.,1.,0.]])
    for sign in (-1,1):
        for i in range(3):
            moved=anchor.copy()
            moved[:3,3]+=room[:,i]*.01*sign
            moved[:3,:3]=Rotation.from_rotvec(room[:,i]*.21*sign).as_matrix()
            goal,_=ref.targets(moved)
            np.testing.assert_allclose(mount@(goal.translation-tcp.translation),expected[:,i]*.01*sign,atol=1e-8)
            previous=ClutchReference(anchor,tcp,heading.basis,rotate).targets(moved)[0]
            np.testing.assert_allclose(goal.rotation,previous.rotation,atol=1e-10)
    ref.reanchor(moved,tcp)
    _,stationary=ref.targets(moved)
    np.testing.assert_allclose(stationary.homogeneous,tcp.homogeneous,atol=1e-10)


def test_manual_axis_config_requires_named_unit_signs(tmp_path,monkeypatch):
    import nero_safe_teleop
    monkeypatch.setattr(nero_safe_teleop,'ROOT',tmp_path)
    (tmp_path/'config').mkdir()
    path=tmp_path/'config/quest_translation.json'
    path.write_text(json.dumps(dict(forward_back=1,up_down=1,left_right=-1)))
    assert translation_signs().tolist()==[-1,1,1]
    path.write_text(json.dumps(dict(forward_back=True,up_down=1,left_right=-1)))
    with pytest.raises(ValueError):translation_signs()


def test_shared_room_heading_survives_sideways_start_and_racing_writers(tmp_path):
    room=('a'*32,3)
    cache=tmp_path/'heading.json'
    start=np.array([[-.17,1.,0.],[.17,1.,0.]])
    end=start.copy()
    end[1,2]=-.15
    first=save_heading(cache,room,(start,end),False,head_rotation=np.eye(3))
    other=end.copy()
    other[1,0]+=.008
    np.testing.assert_array_equal(save_heading(cache,room,(start,other),False),first)
    poses={'l':np.eye(4),'r':np.eye(4),'head':np.eye(4)}
    poses['r'][2,3]=.35
    for ch in ('can1','can0'):
        heading=RoomHeading(load_site_rotation(ch),cache=cache)
        heading.select(room)
        heading.align(poses,{'A':True},1.)
        assert heading.basis is None
        heading.align(poses,{},1.3)
        assert heading.source=='saved_head_mount'
        np.testing.assert_allclose(heading.basis,load_site_rotation(ch))
        heading.select((room[0],4))
        assert heading.basis is None
        heading.align(poses,{},2.)
        np.testing.assert_allclose(heading.basis,load_site_rotation(ch))
    assert read_heading(cache,('b'*32,3)) is None


@pytest.mark.parametrize('direction',[(.15,0,0),(0,0,.15),(0,.15,-.02),(0,0,-.01)])
def test_label_and_level_are_required(direction):
    start=np.array([[0.,0.,0.],[.30,0.,0.]])
    end=start.copy()
    end[1]+=direction
    with pytest.raises(ValueError):stroke_basis(start,end)


def test_full_rate_replay_uses_same_head_relative_samples_as_controller(tmp_path):
    from quest_replay import full_rate_hand
    arm=tmp_path/'can0'
    episode=tmp_path/'episode_0001'
    arm.mkdir();episode.mkdir()
    def write_rows(path,rows):
        path.write_text(''.join(json.dumps(row)+'\n' for row in rows))
    write_rows(arm/'events.jsonl',[dict(event='axes_ready',host_monotonic_ns=1,
               control_input_frame='head_relative_grip',translation_from_head=np.eye(3).tolist())])
    head=np.eye(4)
    hand=np.eye(4)
    hand[:3,3]=[.15,-.1,-.3]
    observed=[]
    for seq in range(3):
        head[:3,:3]=Rotation.from_euler('y',seq*50,degrees=True).as_matrix()
        head[:3,3]=[seq*.23,.9,seq*.08]
        if seq==2:hand[2,3]-=.06
        observed.append(dict(event='quest_input',channel='can0',sequence=seq,t_ns=2+seq,
                             transforms=dict(head=head.tolist(),r=(head@hand).tolist())))
    write_rows(episode/'observations.jsonl',observed)
    write_rows(episode/'commands.jsonl',[dict(event='arm_command',channel='can0',anchor_sequence=0,
               quest_sequence=seq,sent_ns=2+seq,ideal_tcp=np.eye(4).tolist()) for seq in (0,2)])
    samples=full_rate_hand(episode,'can0')[0]
    np.testing.assert_allclose([p for _,p in samples],[[0,0,0],[0,0,0],[0,0,-.06]],atol=1e-12)


def test_unannounced_discontinuities_rotate_epoch_but_continuous_turns_do_not():
    from quest_world import HeadingContinuity
    continuity=HeadingContinuity()
    head=np.eye(4)
    room=('a'*32,3)
    epoch=continuity.update(room,head.copy(),0.,0.)
    for i in range(1,91):
        head[:3,:3]=Rotation.from_euler('y',i,degrees=True).as_matrix()
        head[0,3]+=.003
        assert continuity.update(room,head.copy(),i*.01,i*10)==epoch
    head[0,3]+=1.26
    new_epoch=continuity.update(room,head.copy(),3.83,3830.)
    assert new_epoch!=epoch and continuity.reason=='head_tracking_gap'
    head[:3,:3]=np.eye(3)
    assert continuity.update(room,head,3.84,3840.)!=new_epoch
    assert continuity.reason=='head_pose_discontinuity'


def test_labelled_forward_and_outward_refinement_is_checked_before_replacement(tmp_path):
    cache=tmp_path/'heading.json'
    room=('a'*32,3)
    start=np.array([[0.,0.,0.],[.3,0.,0.]])
    end=start.copy()
    end[1,2]=-.14
    yaw=Rotation.from_euler('y',11,degrees=True).as_matrix()
    labelled=dict(forward_m=[-yaw[:,2]*.14,-yaw[:,2]*.18],
                  outward_m=[-yaw[:,0]*.11,yaw[:,0]*.15])
    labelled={k:np.array(v).tolist() for k,v in labelled.items()}
    save_heading(cache,room,(start,end),True,labelled)
    np.testing.assert_allclose(read_heading(cache,room),yaw,atol=1e-10)
    labelled['outward_m'].reverse()
    with pytest.raises(ValueError):save_heading(cache,room,(start,end),True,labelled)
    np.testing.assert_allclose(read_heading(cache,room),yaw,atol=1e-10)


@pytest.mark.parametrize('ch',['can1','can0'])
def test_field_horizontal_waypoints_and_paths_stay_in_small_startup_disk(ch):
    from nero_safe_teleop import HorizontalCheck
    robot=Model()
    q=np.zeros(7)
    pose=robot.pose(q)
    mount=installed_mounts()[ch][:3,:3]
    guard=HorizontalCheck(pose.translation,mount.T[:,2],5)
    for stand in ([.3,-.2,.5],[-.5,.4,-.3],[0,0,-.6],[.002,0,0]):
        requested=pose.copy()
        requested.translation+=mount.T@np.array(stand)
        mapped=guard.target(requested)
        displacement=mount@(mapped.translation-pose.translation)
        assert abs(displacement[2])<1e-12 and np.linalg.norm(displacement)<=.004000001
        assert guard.contains(mapped.translation)
    assert guard.joint_path(robot,q,q)
    assert not guard.joint_path(robot,q,q+np.array([0,.2,0,0,0,0,0]))
    assert not guard.contains(pose.translation+mount.T@np.array([.0051,0,0]),measured=True)



@pytest.mark.parametrize('interruption',['missing_left','hold_A','gap','unstable_end'])
def test_stroke_rejects_discontinuous_or_unsettled_endpoints(interruption):
    poses={'l':np.eye(4),'r':np.eye(4),'head':np.eye(4)}
    poses['r'][0,3]=.3
    stroke=ForwardStroke()
    stroke.sample(poses,{},1.)
    for i in range(1,51):
        t=1.+i*.02+(.2 if interruption=='gap' and i>=30 else 0.)
        sample=poses.copy()
        buttons={'B':i<50}
        if i>1:poses['r'][2,3]=-.15
        if i==30 and interruption=='missing_left':del sample['l']
        if i==30 and interruption=='hold_A':buttons['A']=True
        if i==50 and interruption=='unstable_end':poses['r'][0,3]+=.06
        points,_=stroke.sample(sample,buttons,t)
        assert points is None
