import numpy as np
import pytest
from capture_sim.handeye import camera_pose, camera_point_to_base
from capture_sim.geometry import wrist_camera_pose, wrist_goal, ik, point
from capture_sim.vision import TagCamera, robust_depth_point
from capture_sim.config import Config
from capture_sim.simulation import Simulation


def test_capture_pose_transforms_moving_camera_without_moving_target():
    target = np.array([.1, .2, .8])
    mount = np.eye(4); mount[:3, 3] = [.03, -.2, .1]
    for angle in [-.6, 0, .8]:
        flange = np.eye(4)
        c,s = np.cos(angle), np.sin(angle)
        flange[:3,:3] = [[c,-s,0],[s,c,0],[0,0,1]]
        flange[:3,3] = [angle/5,0,.5]
        T = camera_pose(flange,mount)
        optical = T[:3,:3].T@(target-T[:3,3])
        result,cov = camera_point_to_base(optical,np.diag([1e-5,2e-5,3e-5]),T)
        np.testing.assert_allclose(result,target,atol=1e-12)
        assert np.linalg.eigvalsh(cov).min()>0
        delivery = T.copy(); delivery[0,3]+=.1
        wrong,_ = camera_point_to_base(optical,np.eye(3)*1e-5,delivery)
        assert np.linalg.norm(wrong-target) == pytest.approx(.1)
    invalid=np.eye(4); invalid[0,0]=-1
    with pytest.raises(ValueError): camera_pose(invalid,mount)


def test_depth_holes_outliers_range_and_edge_rejection():
    K=np.array([[100.,0,10],[0,100,10],[0,0,1]])
    dep=np.full((21,21),.2); dep[9,9]=.49; dep[10,10]=0
    np.testing.assert_allclose(robust_depth_point(dep,[10,10],K),[0,0,.2])
    dep[:]=0; assert robust_depth_point(dep,[10,10],K) is None
    dep[:]=.6; assert robust_depth_point(dep,[10,10],K) is None
    dep[:]=.2; dep[:,10:]=.4
    assert robust_depth_point(dep,[10,10],K) is None
    assert robust_depth_point(dep,[0,0],K) is None


def test_wrist_image_and_depth_roundtrip_at_different_robot_poses():
    cam=TagCamera('d405_wrist'); rng=np.random.default_rng(2)
    for angle in [-.4,0,.4]:
        target=point(angle,.8)
        q=ik(wrist_goal(target,angle,gap=.10),angle)
        cam.set_pose(wrist_camera_pose(q))
        image=cam.render(target,angle,rng,0)
        result=cam.detect(image,0)
        assert result is not None, cam.visibility_reason
        np.testing.assert_allclose(result[0],target,atol=.006)
    T=np.eye(4); cam.set_pose(T)
    assert not cam.visibility([0,2],0)[0]


def test_delayed_wrist_observations_are_already_in_base_coordinates():
    s=Simulation(Config(camera_profile='d405_wrist',amplitude_deg=0,dropout=0,noise_mm=0,latency_ms=100,duration=1))
    s.observe()
    assert s.pending
    measurement=s.pending[0][2].copy()
    # A later robot pose or camera transform must not rewrite queued position.
    T=np.eye(4); T[0,3]=10; s.camera.set_pose(T)
    np.testing.assert_array_equal(s.pending[0][2],measurement)
    np.testing.assert_allclose(measurement,[0,.9],atol=.006)


def test_geometric_occlusion_is_independent_of_planner():
    s=Simulation(Config(camera_profile='d405_wrist',amplitude_deg=0,duration=1))
    # This ray passes through the 130 mm payload before its endpoint.
    assert s.world.camera_occluded(np.array([0.,-.2,.9]),np.array([[0.,.2,.9]]))


def test_d405_blind_or_dropped_frames_never_authorize_contact():
    s=Simulation(Config(camera_profile='d405_wrist',dropout=1,duration=1))
    while not s.done:s.step()
    assert s.plan is None and s.capture_time is None and s.detected==0


def test_flange_buffer_interpolates_rotation_and_refuses_missing_history():
    from capture_sim.handeye import FlangePoseBuffer
    buf=FlangePoseBuffer(max_gap=.04)
    A=np.eye(4);B=np.eye(4)
    angle=.2;c,s=np.cos(angle),np.sin(angle)
    B[:3,:3]=[[c,-s,0],[s,c,0],[0,0,1]];B[0,3]=.02
    buf.add(1,A);buf.add(1.02,B)
    T=buf.at(1.01)
    assert T[0,3]==pytest.approx(.01)
    assert np.arctan2(T[1,0],T[0,0])==pytest.approx(.1)
    for t in [.99,1.03,float('nan')]:
        with pytest.raises(ValueError):buf.at(t)
    buf.add(1.2,B)
    with pytest.raises(ValueError):buf.at(1.1)
    with pytest.raises(ValueError):buf.add(1.1,B)


def test_wrist_default_full_loop_with_latency_and_occlusion():
    s=Simulation(Config(camera_profile='d405_wrist',seed=7))
    while not s.done:s.step()
    assert s.capture_time is not None
    assert s.detected/s.frames > .8
    assert s.max_penetration < .001
    assert all(r['t_delivery'] >= r['t_capture']+.1-1e-8 for r in s.observations)
    # Success remains gated by independent geometry, velocity and freshness.
    assert any(r['capture_condition_met'] and r['state_age_s'] <= s.c.max_age for r in s.records)
