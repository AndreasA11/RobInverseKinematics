import time
from helpers import (
    assert_near,
    assert_quaternion_unit,
    load_robot,
    publish_joint_state,
    wait_for_tf_match,
    get_next_tf,
)
from rosbridge_client import Rosbridge


def test_joint_state_replacement_filtering_and_timestamps():
    with Rosbridge() as ros:
        bot = (
            "<robot name='filter_replace_bot'>"
            "<link name='f_base'/><link name='f_fixed'/><link name='f_l1'/><link name='f_l2'/>"
            "<joint name='j_fixed' type='fixed'><parent link='f_base'/><child link='f_fixed'/>"
            "  <origin xyz='1 0 0'/></joint>"
            "<joint name='j1' type='revolute'><parent link='f_base'/><child link='f_l1'/>"
            "  <origin xyz='0 0 1'/><axis xyz='0 0 1'/><limit lower='-3.14' upper='3.14'/></joint>"
            "<joint name='j2' type='prismatic'><parent link='f_l1'/><child link='f_l2'/>"
            "  <origin xyz='0 0 0'/><axis xyz='1 0 0'/><limit lower='-10' upper='10'/></joint>"
            "</robot>"
        )
        load_robot(ros, bot)
        ros.subscribe("/tf", "tf/tfMessage")

        publish_joint_state(ros, ["j1", "j2", "j_fixed", "unknown_joint_xyz"], [1.5707963, 2.5, 999.0, -50.0], sec=12345, nanosec=67890)
        msg, tfs = wait_for_tf_match(
            ros,
            lambda m, t: "f_l2" in t and abs(t["f_l2"]["transform"]["translation"]["x"] - 2.5) < 1e-3
            and any(e.get("header", {}).get("stamp", {}).get("sec") == 12345 for e in m.get("transforms", []))
        )
        assert_near(tfs["f_fixed"]["transform"]["translation"]["x"], 1.0, 1e-4, "Fixed joint x translation")
        assert_near(tfs["f_fixed"]["transform"]["translation"]["y"], 0.0, 1e-4, "Fixed joint y translation")
        assert_near(tfs["f_fixed"]["transform"]["rotation"]["w"], 1.0, 1e-4, "Fixed joint rot w")
        for entry in msg.get("transforms", []):
            stamp = entry.get("header", {}).get("stamp", {})
            assert stamp.get("sec") == 12345, f"Stamp sec mismatch in /tf: {stamp}"
            assert stamp.get("nanosec") == 67890, f"Stamp nanosec mismatch in /tf: {stamp}"

        publish_joint_state(ros, ["j1"], [0.0], sec=12346, nanosec=0)
        _, tfs2 = wait_for_tf_match(
            ros,
            lambda m, t: "f_l2" in t and abs(t["f_l2"]["transform"]["translation"]["x"] - 0.0) < 1e-3
        )
        assert_near(tfs2["f_l2"]["transform"]["translation"]["x"], 0.0, 1e-3,
                    "Omitted joint j2 must reset to 0.0 under replacement semantics")


def test_tf_completeness_unit_quaternions_and_rate():
    with Rosbridge() as ros:
        bot = (
            "<robot name='rate_bot'>"
            "<link name='base_link'/><link name='l1'/><link name='l2'/>"
            "<joint name='j1' type='revolute'><parent link='base_link'/><child link='l1'/>"
            "  <limit lower='-1' upper='1'/></joint>"
            "<joint name='j2' type='fixed'><parent link='l1'/><child link='l2'/></joint>"
            "</robot>"
        )
        load_robot(ros, bot)
        ros.subscribe("/tf", "tf/tfMessage")

        _, tfs = wait_for_tf_match(ros, lambda m, t: len(t) == 2 and "l1" in t and "l2" in t)
        assert "base_link" not in tfs, "Root link must NOT have an entry in /tf"
        assert tfs["l1"]["header"]["frame_id"] == "base_link", tfs["l1"]
        assert tfs["l2"]["header"]["frame_id"] == "l1", tfs["l2"]
        assert_quaternion_unit(tfs["l1"]["transform"]["rotation"], label="j1 tf rotation")
        assert_quaternion_unit(tfs["l2"]["transform"]["rotation"], label="j2 tf rotation")

        t0 = time.monotonic()
        count = 0
        while count < 5 and (time.monotonic() - t0) < 2.0:
            get_next_tf(ros, timeout=1.0)
            count += 1
        elapsed = time.monotonic() - t0
        rate = (count - 1) / elapsed
        assert rate >= 4.5, f"Publishing rate on /tf is below 5 Hz: measured {rate:.1f} Hz"
