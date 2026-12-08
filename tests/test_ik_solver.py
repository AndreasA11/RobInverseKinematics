import math
from helpers import (
    mat_axis_angle4,
    mat_mul4,
    mat_origin4,
    rot_from_quat,
    rotation_angle_between,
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

ARM_3DOF_FULLRANK_URDF = """<?xml version="1.0"?>
<robot name="arm3_full">
  <link name="base"/><link name="l1"/><link name="l2"/><link name="tip"/>
  <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/>
    <axis xyz="0 0 1"/><limit lower="-3.14" upper="3.14"/></joint>
  <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/>
    <origin xyz="1 0 0"/><axis xyz="0 0 1"/><limit lower="-3.14" upper="3.14"/></joint>
  <joint name="j3" type="prismatic"><parent link="l2"/><child link="tip"/>
    <origin xyz="1 0 0"/><axis xyz="0 0 2"/><limit lower="-2.0" upper="2.0"/></joint>
</robot>"""

SIX_DOF_ARM_URDF = """<?xml version="1.0"?>
<robot name="arm6">
  <link name="base_link"/>
  <link name="link1"/><link name="link2"/><link name="link3"/>
  <link name="link4"/><link name="link5"/><link name="link6"/>
  <joint name="j1" type="revolute"><parent link="base_link"/><child link="link1"/>
    <origin xyz="0 0 0.2"/><axis xyz="0 0 1"/><limit lower="-3.14" upper="3.14"/></joint>
  <joint name="j2" type="revolute"><parent link="link1"/><child link="link2"/>
    <origin xyz="0 0 0.2" rpy="1.5707963267948966 0 0"/><axis xyz="0 0 1"/><limit lower="-2.5" upper="2.5"/></joint>
  <joint name="j3" type="revolute"><parent link="link2"/><child link="link3"/>
    <origin xyz="0.4 0 0"/><axis xyz="0 0 1"/><limit lower="-2.5" upper="2.5"/></joint>
  <joint name="j4" type="revolute"><parent link="link3"/><child link="link4"/>
    <origin xyz="0.4 0 0" rpy="-1.5707963267948966 0 0"/><axis xyz="0 0 1"/><limit lower="-3.14" upper="3.14"/></joint>
  <joint name="j5" type="revolute"><parent link="link4"/><child link="link5"/>
    <origin xyz="0 0 0.3" rpy="1.5707963267948966 0 0"/><axis xyz="0 0 1"/><limit lower="-2.5" upper="2.5"/></joint>
  <joint name="j6" type="revolute"><parent link="link5"/><child link="link6"/>
    <origin xyz="0 0 0.1" rpy="-1.5707963267948966 0 0"/><axis xyz="0 0 1"/><limit lower="-3.14" upper="3.14"/></joint>
</robot>"""


def _two_link_fk(q0: float, q1: float) -> tuple[float, float, float]:
    return (math.cos(q0) + math.cos(q0 + q1), math.sin(q0) + math.sin(q0 + q1), 0.0)


def _arm6_fk(q: list[float]) -> tuple[list[float], list[list[float]]]:
    specs = [
        ((0.0, 0.0, 0.2), (0.0, 0.0, 0.0)),
        ((0.0, 0.0, 0.2), (math.pi / 2, 0.0, 0.0)),
        ((0.4, 0.0, 0.0), (0.0, 0.0, 0.0)),
        ((0.4, 0.0, 0.0), (-math.pi / 2, 0.0, 0.0)),
        ((0.0, 0.0, 0.3), (math.pi / 2, 0.0, 0.0)),
        ((0.0, 0.0, 0.1), (-math.pi / 2, 0.0, 0.0)),
    ]
    t = mat_origin4((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    for (xyz, rpy), qi in zip(specs, q):
        t = mat_mul4(t, mat_origin4(xyz, rpy))
        t = mat_mul4(t, mat_axis_angle4((0.0, 0.0, 1.0), qi))
    pos = [t[0][3], t[1][3], t[2][3]]
    rot = [[t[r][c] for c in range(3)] for r in range(3)]
    return pos, rot


def test_solve_step_position_only_transpose_dls_and_stateless():
    with Rosbridge() as ros:
        ver = set_robot_ik(ros, TWO_LINK_URDF, "tip")
        step_req = {
            "joint_state": {"name": ["shoulder", "elbow"], "position": [0.3, 0.9]},
            "endeffector_frame": "tip",
            "endeffector_pose": {
                "position": {"x": 1.2, "y": 0.8, "z": 0.0},
                "orientation": {"x": 10.0, "y": 20.0, "z": 30.0, "w": 40.0},
            },
            "ik_position_only": True,
            "method": "JacobianTranspose",
            "step_length": 0.05,
            "damping": 0.2,
        }
        res_trans = ros.call_service("/ik/solve_robot_step", step_req)
        assert res_trans.get("result") is True, res_trans
        assert res_trans["values"]["description_version"] == ver, res_trans
        pos_trans = res_trans["values"]["configuration_solution"]["position"]
        assert abs(pos_trans[0] - 0.279054) < 1e-4, pos_trans
        assert abs(pos_trans[1] - 0.897738) < 1e-4, pos_trans

        step_req["method"] = "JacobianPseudoinverse"
        res_dls = ros.call_service("/ik/solve_robot_step", step_req)
        assert res_dls.get("result") is True, res_dls
        pos_dls = res_dls["values"]["configuration_solution"]["position"]
        assert abs(pos_dls[0] - 0.276920) < 1e-4, pos_dls
        assert abs(pos_dls[1] - 0.933812) < 1e-4, pos_dls

        res_dls2 = ros.call_service("/ik/solve_robot_step", step_req)
        assert res_dls2["values"]["configuration_solution"]["position"] == pos_dls, (
            "solve_robot_step must be stateless across identical requests"
        )

        ver3 = set_robot_ik(ros, ARM_3DOF_FULLRANK_URDF, "tip")
        q0, q1, q2 = 0.2, 0.8, 0.1
        target = (1.3, 0.9, 0.5)
        res_undamped = ros.call_service("/ik/solve_robot_step", {
            "joint_state": {"name": ["j1", "j2", "j3"], "position": [q0, q1, q2]},
            "endeffector_frame": "tip",
            "endeffector_pose": {"position": {"x": target[0], "y": target[1], "z": target[2]}},
            "ik_position_only": True,
            "method": "JacobianPseudoinverse",
            "step_length": 0.1,
            "damping": 0.0,
        })
        assert res_undamped.get("result") is True and res_undamped["values"]["description_version"] == ver3, res_undamped
        p_cur = (math.cos(q0) + math.cos(q0 + q1), math.sin(q0) + math.sin(q0 + q1), 2.0 * q2)
        ez = target[2] - p_cur[2]
        sol3 = res_undamped["values"]["configuration_solution"]["position"]
        expected_dq2 = 0.1 * (ez / 2.0)
        assert abs((sol3[2] - q2) - expected_dq2) < 1e-4, (
            f"Undamped pseudoinverse mismatch on prismatic z joint: got {sol3[2] - q2}, expected {expected_dq2}"
        )


def test_solve_step_full_pose_prismatic_and_defaults():
    with Rosbridge() as ros:
        set_robot_ik(ros, SIX_DOF_ARM_URDF, "link6")
        q_init = [0.0, 0.2, -0.3, 0.1, 0.2, -0.1]
        p_cur, r_cur = _arm6_fk(q_init)
        p_tgt = [p_cur[0] + 0.05, p_cur[1] - 0.04, p_cur[2] + 0.03]
        q_tgt = {"x": 0.0, "y": 0.7071067811865476, "z": 0.0, "w": 0.7071067811865476}
        r_tgt = rot_from_quat(q_tgt)
        err0 = math.dist(p_cur, p_tgt) + rotation_angle_between(r_tgt, r_cur)

        for method in ("JacobianTranspose", "JacobianPseudoinverse"):
            res = ros.call_service("/ik/solve_robot_step", {
                "joint_state": {"name": ["j1", "j2", "j3", "j4", "j5", "j6"], "position": q_init},
                "endeffector_frame": "link6",
                "endeffector_pose": {"position": {"x": p_tgt[0], "y": p_tgt[1], "z": p_tgt[2]}, "orientation": q_tgt},
                "ik_position_only": False,
                "method": method,
                "step_length": 0.05,
                "damping": 0.1,
            })
            assert res.get("result") is True, res
            sol = res["values"]["configuration_solution"]
            assert sol["name"] == ["j1", "j2", "j3", "j4", "j5", "j6"], sol
            p_next, r_next = _arm6_fk(sol["position"])
            err1 = math.dist(p_next, p_tgt) + rotation_angle_between(r_tgt, r_next)
            assert err1 < err0, f"{method} 6D step did not reduce error: before={err0}, after={err1}"

        set_robot_ik(ros, TWO_LINK_URDF, "tip")
        res_def = ros.call_service("/ik/solve_robot_step", {
            "joint_state": {"name": ["elbow", "shoulder"], "position": [0.9, 0.3]},
            "endeffector_frame": "tip",
            "endeffector_pose": {"position": {"x": 1.2, "y": 0.8, "z": 0.0}},
        })
        assert res_def.get("result") is True, res_def
        assert res_def["values"]["configuration_solution"]["name"] == ["shoulder", "elbow"], res_def


def test_solve_step_outside_limits_and_error_handling():
    with Rosbridge() as ros:
        ver = set_robot_ik(ros, TWO_LINK_URDF, "tip")
        res_out = ros.call_service("/ik/solve_robot_step", {
            "joint_state": {"name": ["shoulder", "elbow"], "position": [4.5, -3.5]},
            "endeffector_frame": "tip",
            "endeffector_pose": {"position": {"x": 0.5, "y": 0.5, "z": 0.0}},
            "ik_position_only": True,
            "method": "JacobianTranspose",
            "step_length": 0.05,
            "damping": 0.0,
        })
        assert res_out.get("result") is True, res_out
        sol_pos = res_out["values"]["configuration_solution"]["position"]
        assert abs(sol_pos[0] - 4.5) < 0.5 and abs(sol_pos[1] - (-3.5)) < 0.5, (
            f"solve_robot_step clamped starting configuration outside limits: {sol_pos}"
        )

        bad_reqs = [
            {"joint_state": {"name": [], "position": []}, "endeffector_frame": "bad_link",
             "endeffector_pose": {"position": {"x": 1, "y": 0, "z": 0}}},
            {"joint_state": {"name": ["shoulder"], "position": [0.0, 1.0]}, "endeffector_frame": "tip",
             "endeffector_pose": {"position": {"x": 1, "y": 0, "z": 0}}},
            {"joint_state": {"name": ["shoulder"], "position": [False]}, "endeffector_frame": "tip",
             "endeffector_pose": {"position": {"x": 1, "y": 0, "z": 0}}},
            {"joint_state": {"name": ["shoulder"], "position": [0.0]}, "endeffector_frame": "tip"},
        ]
        for req in bad_reqs:
            r = ros.call_service("/ik/solve_robot_step", req)
            assert r.get("result") is False, f"Expected error for {req}: {r}"
            assert bool(r.get("status")), r
            assert r["values"]["description_version"] == ver, r


def test_solve_robot_position_only_transpose_and_dls_convergence():
    with Rosbridge() as ros:
        ver = set_robot_ik(ros, TWO_LINK_URDF, "tip")
        target_pos = _two_link_fk(0.5, 0.5)
        for method, step_len, max_it in [
            ("JacobianPseudoinverse", 0.5, 200),
            ("JacobianTranspose", 0.25, 400),
        ]:
            res = ros.call_service("/ik/solve_robot", {
                "joint_state": {"name": ["shoulder", "elbow"], "position": [0.0, 0.0]},
                "endeffector_frame": "tip",
                "endeffector_pose": {"position": {"x": target_pos[0], "y": target_pos[1], "z": target_pos[2]}},
                "ik_position_only": True,
                "method": method,
                "step_length": step_len,
                "damping": 0.05,
                "position_tolerance": 1e-3,
                "max_iterations": max_it,
            })
            assert res.get("result") is True, f"{method} failed: {res}"
            assert res["values"]["converged"] is True, res
            assert res["values"]["description_version"] == ver, res
            assert res["values"]["final_error"]["orientation"] is None, res
            assert res["values"]["final_error"]["position"] < 1e-3, res
            q_sol = res["values"]["configuration_solution"]["position"]
            fk_pos = _two_link_fk(q_sol[0], q_sol[1])
            fk_err = math.dist(fk_pos, target_pos)
            assert fk_err < 1e-3, f"Returned config FK mismatch: fk_err={fk_err}, reported={res['values']['final_error']}"
            assert abs(fk_err - res["values"]["final_error"]["position"]) < 1e-4, (fk_err, res["values"])

        set_robot_ik(ros, ARM_3DOF_FULLRANK_URDF, "tip")
        res3 = ros.call_service("/ik/solve_robot", {
            "joint_state": {"name": ["j1", "j2", "j3"], "position": [0.1, 0.2, 0.0]},
            "endeffector_frame": "tip",
            "endeffector_pose": {"position": {"x": 1.1, "y": 1.0, "z": 1.4}},
            "ik_position_only": True,
            "method": "JacobianPseudoinverse",
            "step_length": 0.5,
            "damping": 0.02,
            "position_tolerance": 1e-3,
            "max_iterations": 150,
        })
        assert res3.get("result") is True and res3["values"]["converged"] is True, res3
        q3 = res3["values"]["configuration_solution"]["position"]
        assert abs(2.0 * q3[2] - 1.4) < 1e-3, f"Prismatic joint failed to reach z=1.4: {q3}"


def test_solve_robot_full_pose_orientation_convergence_and_rejection():
    with Rosbridge() as ros:
        ver = set_robot_ik(ros, SIX_DOF_ARM_URDF, "link6")
        q_target_quat = {"x": 0.0, "y": 0.7071067811865476, "z": 0.0, "w": 0.7071067811865476}
        target_pos = {"x": 0.45, "y": 0.1, "z": 0.65}
        res = ros.call_service("/ik/solve_robot", {
            "joint_state": {"name": ["j1", "j2", "j3", "j4", "j5", "j6"], "position": [0.0, 0.2, -0.3, 0.1, 0.2, -0.1]},
            "endeffector_frame": "link6",
            "endeffector_pose": {"position": target_pos, "orientation": q_target_quat},
            "ik_position_only": False,
            "method": "JacobianPseudoinverse",
            "step_length": 0.3,
            "damping": 0.1,
            "position_tolerance": 5e-3,
            "orientation_tolerance": 5e-2,
            "max_iterations": 300,
        })
        assert res.get("result") is True and res["values"]["converged"] is True, res
        assert res["values"]["description_version"] == ver, res
        assert res["values"]["final_error"]["position"] < 5e-3, res
        assert res["values"]["final_error"]["orientation"] < 5e-2, res

        q_sol = res["values"]["configuration_solution"]["position"]
        fk_pos, fk_rot = _arm6_fk(q_sol)
        r_tgt = rot_from_quat(q_target_quat)
        pos_err = math.dist(fk_pos, (target_pos["x"], target_pos["y"], target_pos["z"]))
        ori_err = rotation_angle_between(r_tgt, fk_rot)
        assert abs(pos_err - res["values"]["final_error"]["position"]) < 1e-4, (pos_err, res)
        assert abs(ori_err - res["values"]["final_error"]["orientation"]) < 1e-4, (ori_err, res)

        p_start, _ = _arm6_fk([0.0, 0.2, -0.3, 0.1, 0.2, -0.1])
        res_ori_fail = ros.call_service("/ik/solve_robot", {
            "joint_state": {"name": ["j1", "j2", "j3", "j4", "j5", "j6"], "position": [0.0, 0.2, -0.3, 0.1, 0.2, -0.1]},
            "endeffector_frame": "link6",
            "endeffector_pose": {
                "position": {"x": p_start[0], "y": p_start[1], "z": p_start[2]},
                "orientation": {"x": 1.0, "y": 0.0, "z": 0.0, "w": 0.0},
            },
            "ik_position_only": False,
            "method": "JacobianTranspose",
            "step_length": 0.01,
            "damping": 0.0,
            "position_tolerance": 0.5,
            "orientation_tolerance": 1e-3,
            "max_iterations": 1,
        })
        assert res_ori_fail["result"] is False and res_ori_fail["values"]["converged"] is False, (
            f"Converged despite orientation error exceeding tolerance: {res_ori_fail}"
        )


def test_solve_robot_joint_limits_clamped_and_continuous_unclamped():
    urdf = """<?xml version="1.0"?>
<robot name="limit_vs_cont">
  <link name="base"/><link name="l1"/><link name="l2"/><link name="tip"/>
  <joint name="rev" type="revolute"><parent link="base"/><child link="l1"/>
    <axis xyz="0 0 1"/><limit lower="-1.0" upper="1.0"/></joint>
  <joint name="prism" type="prismatic"><parent link="l1"/><child link="l2"/>
    <origin xyz="1 0 0"/><axis xyz="1 0 0"/><limit lower="-0.5" upper="0.5"/></joint>
  <joint name="cont" type="continuous"><parent link="l2"/><child link="tip"/>
    <origin xyz="1 0 0"/><axis xyz="0 0 1"/></joint>
</robot>"""
    with Rosbridge() as ros:
        set_robot_ik(ros, urdf, "tip")
        res_lim = ros.call_service("/ik/solve_robot", {
            "joint_state": {"name": ["rev", "prism", "cont"], "position": [0.0, 0.0, 0.0]},
            "endeffector_frame": "tip",
            "endeffector_pose": {"position": {"x": 0.0, "y": 5.0, "z": 0.0}},
            "ik_position_only": True,
            "method": "JacobianTranspose",
            "step_length": 0.3,
            "damping": 0.0,
            "position_tolerance": 1e-3,
            "max_iterations": 40,
        })
        sol = res_lim["values"]["configuration_solution"]["position"]
        assert -1.0 - 1e-4 <= sol[0] <= 1.0 + 1e-4, f"Revolute joint exceeded limit: {sol[0]}"
        assert -0.5 - 1e-4 <= sol[1] <= 0.5 + 1e-4, f"Prismatic joint exceeded limit: {sol[1]}"

        cont_urdf = """<?xml version="1.0"?>
<robot name="cont_only">
  <link name="base"/><link name="tip"/>
  <joint name="cont_j" type="continuous"><parent link="base"/><child link="tip"/>
    <origin xyz="0 0 0"/><axis xyz="0 0 1"/></joint>
  <joint name="fixed_arm" type="fixed"><parent link="tip"/><child link="ee"/>
    <origin xyz="1 0 0"/></joint>
  <link name="ee"/>
</robot>"""
        set_robot_ik(ros, cont_urdf, "ee")
        target_angle = 3.5
        res_cont = ros.call_service("/ik/solve_robot", {
            "joint_state": {"name": ["cont_j"], "position": [3.0]},
            "endeffector_frame": "ee",
            "endeffector_pose": {"position": {"x": math.cos(target_angle), "y": math.sin(target_angle), "z": 0.0}},
            "ik_position_only": True,
            "method": "JacobianPseudoinverse",
            "step_length": 0.5,
            "damping": 0.01,
            "position_tolerance": 1e-3,
            "max_iterations": 100,
        })
        assert res_cont.get("result") is True and res_cont["values"]["converged"] is True, res_cont
        q_cont = res_cont["values"]["configuration_solution"]["position"][0]
        assert q_cont > math.pi, f"Continuous joint was clamped at pi instead of moving freely: {q_cont}"


def test_solve_robot_zero_iterations_at_target_and_unreachable():
    with Rosbridge() as ros:
        ver = set_robot_ik(ros, TWO_LINK_URDF, "tip")
        p_exact = _two_link_fk(0.4, 0.6)
        res_at = ros.call_service("/ik/solve_robot", {
            "joint_state": {"name": ["shoulder", "elbow"], "position": [0.4, 0.6]},
            "endeffector_frame": "tip",
            "endeffector_pose": {"position": {"x": p_exact[0], "y": p_exact[1], "z": 0.0}},
            "ik_position_only": True,
            "method": "JacobianTranspose",
            "step_length": 0.1,
            "damping": 0.0,
            "position_tolerance": 1e-3,
            "max_iterations": 1,
        })
        assert res_at.get("result") is True and res_at["values"]["converged"] is True, res_at
        assert res_at["values"]["description_version"] == ver, res_at
        assert res_at["values"]["final_error"]["position"] < 1e-4, res_at
        if "iterations" in res_at["values"]:
            assert res_at["values"]["iterations"] == 0, res_at

        res_unreach = ros.call_service("/ik/solve_robot", {
            "joint_state": {"name": ["shoulder", "elbow"], "position": [0.0, 0.0]},
            "endeffector_frame": "tip",
            "endeffector_pose": {"position": {"x": 10.0, "y": 10.0, "z": 0.0}},
            "ik_position_only": True,
            "method": "JacobianTranspose",
            "step_length": 0.1,
            "damping": 0.0,
            "position_tolerance": 1e-3,
            "max_iterations": 20,
        })
        assert res_unreach["result"] is False, res_unreach
        assert res_unreach["values"]["converged"] is False, res_unreach
        assert bool(res_unreach.get("status")), res_unreach
        sol_u = res_unreach["values"]["configuration_solution"]["position"]
        assert -3.0 - 1e-4 <= sol_u[0] <= 3.0 + 1e-4, sol_u
        assert -2.0 - 1e-4 <= sol_u[1] <= 2.0 + 1e-4, sol_u
        fk_u = _two_link_fk(sol_u[0], sol_u[1])
        dist_u = math.dist(fk_u, (10.0, 10.0, 0.0))
        assert abs(dist_u - res_unreach["values"]["final_error"]["position"]) < 1e-4, (dist_u, res_unreach)
