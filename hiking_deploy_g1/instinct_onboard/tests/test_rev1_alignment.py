"""Check the compiled MuJoCo limits against the official rev 1.0 contract."""

import sys
import json
from pathlib import Path

import mujoco
import numpy as np

from instinct_onboard.robot_cfgs import G1_29Dof_TorsoBase, G1_29Dof_TorsoBaseRev1

HIKING = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(HIKING / "sim2sim"))
from align_leggedlab import align_model, apply_inertials, clip_ray_distance


def test_rev1_profile_does_not_change_legacy_limits():
    for name in ("left_hip_roll_joint", "right_hip_roll_joint"):
        i = G1_29Dof_TorsoBase.sim_joint_names.index(name)
        assert G1_29Dof_TorsoBase.torque_limits[i] == 88
        assert G1_29Dof_TorsoBaseRev1.torque_limits[i] == 139


def test_compiled_model_enforces_rev1_effort_limits():
    model = mujoco.MjModel.from_xml_path(str(HIKING / "sim2sim/assets/scene/scene_29dof_stairs.xml"))
    bundle = HIKING / "policies/g1_d435_5800"
    width, height, period = align_model(model, bundle)
    assert (width, height) == (85, 48)
    assert np.isclose(period, 0.02)
    assert np.isclose(model.opt.timestep, 0.005)
    assert model.vis.quality.offsamples == 0
    data = mujoco.MjData(model)
    data.ctrl[:] = 1e6
    mujoco.mj_forward(model, data)
    for name, limit in (
        ("left_hip_roll_joint", 139),
        ("right_hip_roll_joint", 139),
        ("left_ankle_pitch_joint", 35),
        ("waist_pitch_joint", 35),
    ):
        j = model.joint(name)
        np.testing.assert_allclose(data.qfrc_actuator[j.dofadr], limit)
    np.testing.assert_allclose(model.camera("depth_camera").fovy, 59.3639078325)


def test_servo_limits_force_without_clipping_position_drive():
    model = mujoco.MjModel.from_xml_path(str(HIKING / "sim2sim/assets/scene/scene_29dof_stairs.xml"))
    align_model(model, HIKING / "policies/g1_d435_5800")
    data = mujoco.MjData(model)
    joint = model.joint("left_knee_joint")
    motor = np.flatnonzero(model.actuator_trnid[:, 0] == joint.id)[0]
    data.qpos[joint.qposadr] = 2.0
    data.qvel[joint.dofadr] = 0.5
    model.actuator_biasprm[motor, 1:3] = [-200, -5]
    # A drive above the force limit can still produce zero net servo force.
    data.ctrl[motor] = 200 * 2.0 + 5 * 0.5
    mujoco.mj_forward(model, data)
    np.testing.assert_allclose(data.qfrc_actuator[joint.dofadr], 0.0, atol=1e-10)
    data.ctrl[motor] += 1000
    mujoco.mj_forward(model, data)
    np.testing.assert_allclose(data.qfrc_actuator[joint.dofadr], 139.0)


def test_ray_range_is_not_optical_z_range():
    depth = np.full((3, 3), 4.9, dtype=np.float32)
    clipped = clip_ray_distance(depth, 90.0, 5.0)
    assert clipped[1, 1] == depth[1, 1]
    assert clipped[0, 0] == 0.0
    assert clipped[1, 0] == 0.0


def test_measured_inertials_update_compiled_mass_and_full_tensor(tmp_path):
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><worldbody><body name="pelvis"><freejoint/>'
        '<geom type="sphere" size="0.1" mass="1"/></body></worldbody></mujoco>'
    )
    tensor = np.array([[0.02, 0.003, 0.0], [0.003, 0.03, 0.002], [0.0, 0.002, 0.04]])
    path = tmp_path / "inertials.json"
    path.write_text(json.dumps({"pelvis": {"mass": 3.0, "com": [0.1, 0.2, 0.0], "inertia": tensor.tolist()}}))
    apply_inertials(model, path)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    body = model.body("pelvis")
    np.testing.assert_allclose(model.body_subtreemass[body.id], 3.0)
    np.testing.assert_allclose(data.subtree_com[body.id], [0.1, 0.2, 0.0])
    rotation = np.empty(9)
    mujoco.mju_quat2Mat(rotation, body.iquat)
    rotation = rotation.reshape(3, 3)
    np.testing.assert_allclose(rotation @ np.diag(body.inertia) @ rotation.T, tensor, atol=1e-12)
