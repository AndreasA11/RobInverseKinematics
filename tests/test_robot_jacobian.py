import math
import time
from helpers import (
    mat_axis_angle4,
    mat_mul4,
    mat_origin4,
    set_robot_ik,
)
from rosbridge_client import Rosbridge

TWO_LINK_URDF = """<?xml version="1.0"?>
<robot name="two_link">
  <link name="base"/><link name="upper"/><link name="fore"/><link name="tip"/>
  <joint name="shoulder" type="revolute"><parent link="base"/><child link="upper"/>
    <axis xyz="0 0 1"/><limit lower="-3.0" upper="3.0"/></joint>
  <joint name="elbow" type="revolute"><parent link="upper"/><child link="fore"/>
    <origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-2.0" upper="2.0"/></joint>
  <joint name="tip_mount" type="fixed"><parent link="fore"/><child link="tip"/>
    <origin xyz="1 0 0"/></joint>
</robot>"""

SPATIAL_URDF = """<?xml version="1.0"?>
<robot name="spatial_bot">
  <link name="base"/><link name="l1"/><link name="l1_off"/><link name="l2"/><link name="l3"/><link name="tip"/>
  <joint name="j1" type="continuous"><parent link="base"/><child link="l1"/>
    <origin xyz="0.2 0.3 0.4" rpy="0.3 -0.4 0.5"/><axis xyz="1 2 2"/></joint>
  <joint name="j_mid_fixed" type="fixed"><parent link="l1"/><child link="l1_off"/>
    <origin xyz="0.5 -0.2 0.1" rpy="0.2 0.1 -0.3"/></joint>
  <joint name="j2" type="revolute"><parent link="l1_off"/><child link="l2"/>
    <origin xyz="0.6 0.1 0.2" rpy="-0.2 0.5 0.1"/><axis xyz="0 2 0"/><limit lower="-3.14" upper="3.14"/></joint>
  <joint name="j3" type="revolute"><parent link="l2"/><child link="l3"/>
    <origin xyz="0.4 0.3 -0.1" rpy="0.1 -0.2 0.4"/><axis xyz="0 0 -1"/><limit lower="-3.14" upper="3.14"/></joint>
  <joint name="j_tip_fixed" type="fixed"><parent link="l3"/><child link="tip"/>
    <origin xyz="0.2 0 0.1" rpy="0 0 0"/></joint>
</robot>"""

TREE_URDF = """<?xml version="1.0"?>
<robot name="tree_bot">
  <link name="base"/>
  <link name="left_1"/><link name="left_tip"/>
  <link name="right_1"/><link name="right_tip"/>
  <joint name="left_j1" type="revolute"><parent link="base"/><child link="left_1"/>
    <axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
  <joint name="left_j2" type="prismatic"><parent link="left_1"/><child link="left_tip"/>
    <origin xyz="1 0 0" rpy="0 0 1.5707963267948966"/><axis xyz="2 0 0"/><limit lower="-3" upper="3"/></joint>
  <joint name="right_j1" type="revolute"><parent link="base"/><child link="right_1"/>
    <axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
  <joint name="right_j2" type="revolute"><parent link="right_1"/><child link="right_tip"/>
    <origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
</robot>"""


def _spatial_fk_and_axes(q0: float, q1: float, q2: float):
    t_j1_pre = mat_origin4((0.2, 0.3, 0.4), (0.3, -0.4, 0.5))
    t_l1 = mat_mul4(t_j1_pre, mat_axis_angle4((1.0, 2.0, 2.0), q0))
    t_l1_off = mat_mul4(t_l1, mat_origin4((0.5, -0.2, 0.1), (0.2, 0.1, -0.3)))
    t_j2_pre = mat_mul4(t_l1_off, mat_origin4((0.6, 0.1, 0.2), (-0.2, 0.5, 0.1)))
    t_l2 = mat_mul4(t_j2_pre, mat_axis_angle4((0.0, 2.0, 0.0), q1))
    t_j3_pre = mat_mul4(t_l2, mat_origin4((0.4, 0.3, -0.1), (0.1, -0.2, 0.4)))
    t_l3 = mat_mul4(t_j3_pre, mat_axis_angle4((0.0, 0.0, -1.0), q2))
    t_tip = mat_mul4(t_l3, mat_origin4((0.2, 0.0, 0.1), (0.0, 0.0, 0.0)))

    def rot_vec(t, v):
        return (
            t[0][0] * v[0] + t[0][1] * v[1] + t[0][2] * v[2],
            t[1][0] * v[0] + t[1][1] * v[1] + t[1][2] * v[2],
            t[2][0] * v[0] + t[2][1] * v[1] + t[2][2] * v[2],
        )

    p_e = (t_tip[0][3], t_tip[1][3], t_tip[2][3])
    axes = (
        rot_vec(t_j1_pre, (1.0 / 3.0, 2.0 / 3.0, 2.0 / 3.0)),
        rot_vec(t_j2_pre, (0.0, 1.0, 0.0)),
        rot_vec(t_j3_pre, (0.0, 0.0, -1.0)),
    )
    return p_e, axes


def test_jacobian_two_link_worked_example_and_version():
    with Rosbridge() as ros:
        ver = set_robot_ik(ros, TWO_LINK_URDF, "tip")
        expected = [
            [-1.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            [-1.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        ]

        for names, pos in [
            (["shoulder", "elbow"], [0.0, math.pi / 2.0]),
            (["elbow", "shoulder"], [math.pi / 2.0, 0.0]),
        ]:
            reply = ros.call_service("/ik/robot_jacobian", {
                "joint_state": {"name": names, "position": pos},
                "endeffector_frame": "tip",
            })
            assert reply.get("result") is True, f"Jacobian failed for {names}: {reply}"
            assert reply["values"]["description_version"] == ver, reply
            assert reply["values"]["joint_names"] == ["shoulder", "elbow"], reply
            actual = reply["values"]["jacobian"]
            assert len(actual) == 2, reply
            for exp_row, act_row in zip(expected, actual):
                for e, a in zip(exp_row, act_row):
                    assert abs(e - a) < 1e-4, f"Mismatch for {names}: {act_row} vs {exp_row}"


def test_jacobian_3d_nonunit_axis_rpy_origin_and_finite_diff():
    with Rosbridge() as ros:
        ver = set_robot_ik(ros, SPATIAL_URDF, "tip")
        q = [0.4, -0.5, 0.7]
        reply = ros.call_service("/ik/robot_jacobian", {
            "joint_state": {"name": ["j1", "j2", "j3"], "position": q},
            "endeffector_frame": "tip",
        })
        assert reply.get("result") is True, f"Spatial Jacobian failed: {reply}"
        assert reply["values"]["description_version"] == ver, reply
        assert reply["values"]["joint_names"] == ["j1", "j2", "j3"], reply
        jac = reply["values"]["jacobian"]
        assert len(jac) == 3, reply

        _, axes = _spatial_fk_and_axes(q[0], q[1], q[2])
        h = 1e-6
        for idx in range(3):
            qp = list(q)
            qm = list(q)
            qp[idx] += h
            qm[idx] -= h
            pp, _ = _spatial_fk_and_axes(qp[0], qp[1], qp[2])
            pm, _ = _spatial_fk_and_axes(qm[0], qm[1], qm[2])
            dv = [(pp[c] - pm[c]) / (2.0 * h) for c in range(3)]
            for c in range(3):
                assert abs(jac[idx][c] - dv[c]) < 1e-4, (
                    f"Linear Jacobian row {idx} col {c}: got {jac[idx][c]}, expected {dv[c]}"
                )
                assert abs(jac[idx][3 + c] - axes[idx][c]) < 1e-4, (
                    f"Angular Jacobian row {idx} col {c}: got {jac[idx][3 + c]}, expected {axes[idx][c]}"
                )


def test_jacobian_prismatic_unnormalized_and_branch_isolation():
    with Rosbridge() as ros:
        ver = set_robot_ik(ros, TREE_URDF, "left_tip")
        reply = ros.call_service("/ik/robot_jacobian", {
            "joint_state": {
                "name": ["left_j2", "right_j1"],
                "position": [1.0, "not_a_number"],
            },
            "endeffector_frame": "left_tip",
        })
        assert reply.get("result") is True, f"Tree Jacobian failed: {reply}"
        assert reply["values"]["description_version"] == ver, reply
        assert reply["values"]["joint_names"] == ["left_j1", "left_j2"], reply

        expected = [
            [-2.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            [0.0, 2.0, 0.0, 0.0, 0.0, 0.0],
        ]
        for exp_row, act_row in zip(expected, reply["values"]["jacobian"]):
            for e, a in zip(exp_row, act_row):
                assert abs(e - a) < 1e-4, f"Expected {exp_row}, got {act_row}"


def test_jacobian_accepts_positions_outside_limits_and_continuous():
    urdf = """<?xml version="1.0"?>
<robot name="limits_check_bot">
  <link name="base"/><link name="l1"/><link name="l2"/><link name="tip"/>
  <joint name="j_rev" type="revolute"><parent link="base"/><child link="l1"/>
    <axis xyz="0 0 1"/><limit lower="-0.5" upper="0.5"/></joint>
  <joint name="j_prism" type="prismatic"><parent link="l1"/><child link="l2"/>
    <origin xyz="1 0 0"/><axis xyz="1 0 0"/><limit lower="-0.2" upper="0.2"/></joint>
  <joint name="j_cont" type="continuous"><parent link="l2"/><child link="tip"/>
    <origin xyz="0.5 0 0"/><axis xyz="0 0 1"/></joint>
</robot>"""
    with Rosbridge() as ros:
        set_robot_ik(ros, urdf, "tip")
        q_rev, q_prism = 2.0, 3.0
        reply = ros.call_service("/ik/robot_jacobian", {
            "joint_state": {"name": ["j_rev", "j_prism", "j_cont"], "position": [q_rev, q_prism, 7.5]},
            "endeffector_frame": "tip",
        })
        assert reply.get("result") is True, f"Outside-limit joint_state rejected: {reply}"
        jac = reply["values"]["jacobian"]
        r_total = 1.0 + q_prism + 0.5
        exp_rev_vx = -r_total * math.sin(q_rev)
        exp_rev_vy = r_total * math.cos(q_rev)
        exp_prism_vx = math.cos(q_rev)
        exp_prism_vy = math.sin(q_rev)
        assert abs(jac[0][0] - exp_rev_vx) < 1e-4 and abs(jac[0][1] - exp_rev_vy) < 1e-4, (
            f"Input joint_state was clamped instead of used as given: {jac[0]}"
        )
        assert abs(jac[1][0] - exp_prism_vx) < 1e-4 and abs(jac[1][1] - exp_prism_vy) < 1e-4, (
            f"Prismatic row mismatch outside limits: {jac[1]}"
        )


def test_jacobian_rejects_errors_and_recovers_on_new_urdf():
    with Rosbridge() as ros:
        ver = set_robot_ik(ros, TWO_LINK_URDF, "tip")

        bad_cases = [
            ("unknown frame", {"joint_state": {"name": [], "position": []}, "endeffector_frame": "nope"}),
            ("mismatched lengths", {"joint_state": {"name": ["shoulder"], "position": [0.0, 1.0]}, "endeffector_frame": "tip"}),
            ("boolean position", {"joint_state": {"name": ["shoulder"], "position": [True]}, "endeffector_frame": "tip"}),
            ("string position", {"joint_state": {"name": ["shoulder"], "position": ["abc"]}, "endeffector_frame": "tip"}),
        ]
        for label, req in bad_cases:
            r = ros.call_service("/ik/robot_jacobian", req)
            assert r.get("result") is False, f"{label} should fail: {r}"
            assert bool(r.get("status")), f"{label} needs non-empty status: {r}"
            assert r.get("values", {}).get("description_version") == ver, f"{label} version mismatch: {r}"

        bad_set = ros.call_service("/param_server/set_param", {"name": "robot_description", "value": "<broken xml"})
        assert bad_set.get("result") is True, bad_set
        bad_ver = bad_set["values"]["version"]
        deadline = time.monotonic() + 2.5
        while time.monotonic() < deadline:
            r_bad = ros.call_service("/ik/robot_jacobian", {
                "joint_state": {"name": [], "position": []},
                "endeffector_frame": "tip",
            })
            if r_bad.get("values", {}).get("description_version") in (ver, bad_ver):
                break
            time.sleep(0.05)
        assert isinstance(r_bad.get("values", {}).get("description_version"), int), r_bad

        rec_ver = set_robot_ik(ros, TWO_LINK_URDF, "tip")
        assert rec_ver > bad_ver, (rec_ver, bad_ver)
        r_ok = ros.call_service("/ik/robot_jacobian", {
            "joint_state": {"name": ["shoulder", "elbow"], "position": [0.0, math.pi / 2.0]},
            "endeffector_frame": "tip",
        })
        assert r_ok.get("result") is True and r_ok["values"]["description_version"] == rec_ver, r_ok


def test_jacobian_large_urdf_near_one_mib():
    chunks = ['<?xml version="1.0"?>\n<robot name="large_ik_bot">\n  <link name="base"/>\n']
    for i in range(1, 10000):
        chunks.append(f'  <link name="l{i}"/><joint name="j{i}" type="fixed"><parent link="base"/><child link="l{i}"/></joint>\n')
    chunks.append('  <link name="ee"/>\n')
    chunks.append('  <joint name="jee" type="revolute"><parent link="base"/><child link="ee"/><origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>\n')
    chunks.append('</robot>\n')
    large_urdf = "".join(chunks)
    assert len(large_urdf.encode("utf-8")) > 750 * 1024

    with Rosbridge() as ros:
        ver = set_robot_ik(ros, large_urdf, "ee", timeout=5.0)
        reply = ros.call_service("/ik/robot_jacobian", {
            "joint_state": {"name": ["jee"], "position": [0.5]},
            "endeffector_frame": "ee",
        }, timeout=5.0)
        assert reply.get("result") is True, reply
        assert reply["values"]["description_version"] == ver, reply
        assert reply["values"]["joint_names"] == ["jee"], reply
