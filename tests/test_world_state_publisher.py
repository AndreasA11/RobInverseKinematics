from helpers import (
    assert_near,
    assert_vector_near,
    assert_column_major_matrix,
    load_robot,
    reset_global_pose,
    wait_for_world_match,
)
from rosbridge_client import Rosbridge


def test_world_state_column_major_and_global_pose():
    with Rosbridge() as ros:
        reset_global_pose(ros)
        bot = (
            "<robot name='root_test_bot'>"
            "<link name='base_plate'/><link name='probe'/>"
            "<joint name='j_probe' type='fixed'><parent link='base_plate'/><child link='probe'/>"
            "  <origin xyz='1.5 2.5 3.5' rpy='0.2 0.4 0.6'/></joint>"
            "</robot>"
        )
        load_robot(ros, bot)
        ros.subscribe("/xform_world", "xform_world/MatrixTransformArray")

        _, matrices = wait_for_world_match(
            ros, lambda msg, m: "base_plate" in m and "probe" in m and abs(m["base_plate"][12]) < 1e-3
        )
        base_m = matrices["base_plate"]
        identity = [
            1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0
        ]
        for idx in range(16):
            assert_near(base_m[idx], identity[idx], 1e-4, f"base_plate matrix[{idx}]")

        m = matrices["probe"]
        assert_column_major_matrix(m, label="probe column-major format")
        assert_vector_near((m[12], m[13], m[14]), (1.5, 2.5, 3.5), tol=1e-3, label="probe translation")

        pose_bot = (
            "<robot name='pose_comp_bot'>"
            "<link name='p_root'/><link name='p_tip'/>"
            "<joint name='p_joint' type='fixed'><parent link='p_root'/><child link='p_tip'/>"
            "  <origin xyz='1 0 0'/></joint>"
            "</robot>"
        )
        load_robot(ros, pose_bot)
        ros.advertise("/global_pose", "geometry_msgs/Pose")
        ros.publish("/global_pose", {
            "position": {"x": 10.0, "y": 0.0, "z": 5.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.7071067811865476, "w": 0.7071067811865476}
        })
        _, matrices2 = wait_for_world_match(
            ros,
            lambda msg, m2: "p_root" in m2 and "p_tip" in m2 and abs(m2["p_root"][12] - 10.0) < 1e-3
        )
        root_m = matrices2["p_root"]
        assert_vector_near((root_m[12], root_m[13], root_m[14]), (10.0, 0.0, 5.0),
                           tol=1e-3, label="p_root global translation")
        tip_m = matrices2["p_tip"]
        assert_vector_near((tip_m[12], tip_m[13], tip_m[14]), (10.0, 1.0, 5.0),
                           tol=1e-3, label="p_tip composed world translation (T_global * T_local)")
        reset_global_pose(ros)


def test_world_state_dynamic_reload_and_large_urdf():
    with Rosbridge() as ros:
        bot_a = (
            "<robot name='first_generation_bot'>"
            "<link name='gen_a_root'/><link name='gen_a_child'/>"
            "<joint name='j_a' type='fixed'><parent link='gen_a_root'/><child link='gen_a_child'/></joint>"
            "</robot>"
        )
        load_robot(ros, bot_a)
        ros.subscribe("/xform_world", "xform_world/MatrixTransformArray")
        wait_for_world_match(ros, lambda msg, m: "gen_a_root" in m)

        bot_b = (
            "<robot name='second_generation_bot'>"
            "<link name='gen_b_root'/><link name='gen_b_child'/>"
            "<joint name='j_b' type='fixed'><parent link='gen_b_root'/><child link='gen_b_child'/></joint>"
            "</robot>"
        )
        load_robot(ros, bot_b)

        _, matrices = wait_for_world_match(
            ros, lambda msg, m: "gen_b_root" in m and "gen_b_child" in m
        )
        assert "gen_a_root" not in matrices, "Old robot link 'gen_a_root' still present after reload!"
        assert "gen_a_child" not in matrices, "Old robot link 'gen_a_child' still present after reload!"

        padding = "<!-- " + ("Z" * (850 * 1024)) + " -->"
        large_urdf = (
            f"<robot name='large_scale_bot'>{padding}"
            "<link name='huge_base'/><link name='huge_tip'/>"
            "<joint name='huge_j' type='fixed'><parent link='huge_base'/><child link='huge_tip'/></joint>"
            "</robot>"
        )
        _, st_large = load_robot(ros, large_urdf, timeout=5.0)
        assert st_large["accepted"] is True, f"Large URDF (>800 KiB) was rejected: {st_large}"
        assert st_large["root_link"] == "huge_base"

        g_reply = ros.call_service("/param_server/get_param", {"name": "robot_description"}, timeout=5.0)
        assert g_reply.get("result") is True, f"get_param failed for large URDF: {g_reply}"
        assert len(g_reply["values"]["value"]) == len(large_urdf)
