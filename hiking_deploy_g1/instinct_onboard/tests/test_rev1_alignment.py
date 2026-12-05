"""Check that the G1 Rev1 profile leaves legacy torque limits intact."""

from instinct_onboard.robot_cfgs import G1_29Dof_TorsoBase, G1_29Dof_TorsoBaseRev1


def test_rev1_profile_does_not_change_legacy_limits():
    for name in ("left_hip_roll_joint", "right_hip_roll_joint"):
        i = G1_29Dof_TorsoBase.sim_joint_names.index(name)
        assert G1_29Dof_TorsoBase.torque_limits[i] == 88
        assert G1_29Dof_TorsoBaseRev1.torque_limits[i] == 139
