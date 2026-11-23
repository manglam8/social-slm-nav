"""The holonomic (T1.6c) and differential-drive (T1.6b) set-ups must differ only where intended."""
import difflib
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]


def changed_lines(a: Path, b: Path):
    diff = difflib.unified_diff(a.read_text().splitlines(), b.read_text().splitlines(), lineterm="", n=0)
    return [l for l in diff if l[:1] in "+-" and not l.startswith(("+++", "---"))]


def test_worlds_differ_only_inside_the_robot_model():
    for name in ("corridor.sdf", "corridor_holo.sdf"):
        text = (REPO / "sim/worlds" / name).read_text()
        assert '<world name="corridor">' in text  # pause service /world/corridor/control
        assert '<model name="robot">' in text and "<pose>1 0 0 0 0 0</pose>" in text
        assert "OdometryPublisher" in text and "<radius>0.22</radius>" in text
    diff = changed_lines(REPO / "sim/worlds/corridor.sdf", REPO / "sim/worlds/corridor_holo.sdf")
    text = (REPO / "sim/worlds/corridor_holo.sdf").read_text()
    robot = text[text.index("<!-- Holonomic robot"):text.index("</model>", text.index('<model name="robot">'))]
    for line in diff:
        if line.startswith("+"):
            assert line[1:].strip() in robot, line
    assert "VelocityControl" in text and "DiffDrive" not in text


def test_nav2_configs_differ_only_in_listed_keys():
    allowed = ("motion_model", "vy_std", "vy_max", "max_velocity", "min_velocity", "max_accel", "max_decel",
               "robot_model_type", "critics:", "TwirlingCritic", "twirling_cost", "enabled: true", "# T1.6c",
               "# sim/tests/test_drive_variants.py")
    diff = changed_lines(REPO / "configs/b1_nav2.yaml", REPO / "configs/b1_nav2_holo.yaml")
    assert diff
    for line in diff:
        assert any(k in line for k in allowed), line
