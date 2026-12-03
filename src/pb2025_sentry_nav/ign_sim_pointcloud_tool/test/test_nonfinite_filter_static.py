from pathlib import Path

SOURCE = Path(__file__).resolve().parents[1] / "src" / "point_cloud_converter.cpp"


def test_converter_drops_non_finite_gazebo_returns_before_angle_math():
    source = SOURCE.read_text(encoding="utf-8")
    guard = "if (!std::isfinite(old_point.x) || !std::isfinite(old_point.y) || !std::isfinite(old_point.z))"
    assert guard in source
    assert source.index(guard) < source.index("float vertical_angle")


def test_converter_marks_filtered_cloud_dense_after_nonfinite_drops():
    source = SOURCE.read_text(encoding="utf-8")
    assert "converted_pc->is_dense = true;" in source
    assert "new_pc->is_dense = false;" not in source
