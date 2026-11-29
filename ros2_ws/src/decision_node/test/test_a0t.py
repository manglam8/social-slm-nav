from decision_node.prompts import Person, a0t_prompt, free_space, standing_pair


def test_standing_pair_found_and_described():
    a = Person(1, 4.0, 1.0, 0.0, 0.0)
    b = Person(2, 4.0, -0.3, 0.0, 0.0)
    walker = Person(3, 6.0, 0.0, -0.8, 0.0)
    assert standing_pair([a, b, walker], a) is b
    text = a0t_prompt(a, b)
    assert "Two people are standing still" in text and "1.3 m apart" in text
    assert "one to your left, the other to your right" in text
    assert text.endswith("LEFT, RIGHT or STRAIGHT?")


def test_no_pair_when_moving_or_far():
    a = Person(1, 4.0, 1.0, 0.0, 0.0)
    assert standing_pair([a, Person(2, 4.0, -0.3, -0.6, 0.0)], a) is None   # other is walking
    assert standing_pair([a, Person(2, 7.0, -0.3, 0.0, 0.0)], a) is None    # 3.3 m away
    assert standing_pair([Person(1, 4.0, 1.0, 0.5, 0.0), Person(2, 4.0, -0.3, 0.0, 0.0)],
                         Person(1, 4.0, 1.0, 0.5, 0.0)) is None             # target walking


def test_free_space_s4_geometry():
    between, right, left = free_space(0.95, -0.32, 1.5)
    assert round(between, 2) == 0.57 and round(right, 2) == 0.83 and round(left, 2) == 0.20
    text = a0t_prompt(Person(1, 4.0, 0.95, 0, 0), Person(2, 4.0, -0.32, 0, 0), (between, right, left))
    assert "Free space: about 0.6 m between them, 0.8 m past the one on your right, 0.2 m past the one on your left." in text
    assert "You are 0.44 m wide." in text and text.endswith("LEFT, RIGHT or STRAIGHT?")
