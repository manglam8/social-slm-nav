"""Diagnostic checks of declared frame labels, without ROS or TF2.

Matching labels do not establish correct axes, timestamps, velocity semantics or
publisher labeling. These checks neither transform coordinates nor gate motion.
"""


def classify_frames(odom_pose_frame: str | None, odom_twist_frame: str | None,
                    people_frame: str | None, goal_frame: str = "map") -> tuple[str, ...]:
    """Report missing labels and violations of A0's current common-frame assumption.

    Odometry twist belongs to the child frame, so it is NOT required to equal the
    pose frame. No robot body-frame name is assumed. Labels are compared exactly;
    this function does not normalize names or inspect the transform tree.
    """
    issues = []
    frames = (("odometry pose", odom_pose_frame),
              ("odometry child/twist", odom_twist_frame), ("pedestrian", people_frame))
    valid = {}
    for label, frame in frames:
        valid[label] = isinstance(frame, str) and bool(frame.strip())
        if frame is None:
            issues.append(f"missing {label} frame ID")
        elif not isinstance(frame, str):
            issues.append(f"invalid {label} frame ID (expected a nonempty string)")
        elif not frame.strip():
            issues.append(f"empty {label} frame ID")
    if (valid["odometry pose"] and valid["pedestrian"]
            and odom_pose_frame != people_frame):
        issues.append(f"input position frames differ: odometry={odom_pose_frame!r}, "
                      f"pedestrian={people_frame!r}")
    if valid["odometry pose"] and odom_pose_frame != goal_frame:
        issues.append(f"odometry pose frame {odom_pose_frame!r} differs from "
                      f"Nav2 goal frame {goal_frame!r}")
    return tuple(issues)
