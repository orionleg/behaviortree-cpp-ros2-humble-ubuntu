from pathlib import Path

HEADER = (
    Path(__file__).resolve().parents[1]
    / "include/behaviortree_ros2/bt_topic_pub_action_node.hpp"
)


def test_zero_duration_publisher_succeeds_on_first_tick():
    source = HEADER.read_text(encoding="utf-8")
    assert "if (duration_ == msec(0))" in source
    assert "return NodeStatus::SUCCESS;" in source[source.index("if (duration_ == msec(0))") :]
