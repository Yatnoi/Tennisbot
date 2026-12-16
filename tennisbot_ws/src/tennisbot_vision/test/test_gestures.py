import numpy as np

from tennisbot_vision.gestures import gestures

# A person facing the camera, shoulders 100 px wide: their left is the image's right.
BASE = {0: (500, 300), 5: (550, 400), 6: (450, 400), 7: (570, 500), 8: (430, 500),
        9: (575, 590), 10: (425, 590), 11: (540, 650), 12: (460, 650)}


def person(**moves):
    names = {'l_elbow': 7, 'r_elbow': 8, 'l_wrist': 9, 'r_wrist': 10}
    points = np.zeros((17, 3))
    for i, (x, y) in BASE.items():
        points[i] = (x, y, .9)
    for name, (x, y) in moves.items():
        points[names[name]] = (x, y, .9)
    return points


def test_standing_still_is_no_gesture():
    assert gestures(person()) == set()


def test_both_hands_up():
    assert gestures(person(l_wrist=(570, 200), r_wrist=(430, 200))) == {'both_up'}


def test_one_hand_up_is_the_persons_own_side():
    assert gestures(person(l_wrist=(570, 200))) == {'left_up'}
    assert gestures(person(r_wrist=(430, 200))) == {'right_up'}


def test_hand_at_face_height_is_not_up():
    assert gestures(person(l_wrist=(560, 300))) == set()


def test_crossed_overhead():
    assert gestures(person(l_wrist=(470, 200), r_wrist=(530, 200))) == {'both_up', 'x_overhead'}


def test_arms_out():
    found = gestures(person(l_elbow=(650, 400), r_elbow=(350, 400),
                            l_wrist=(750, 405), r_wrist=(250, 405)))
    assert found == {'arms_out'}


def test_unsure_keypoints_give_nothing():
    points = person(l_wrist=(570, 200), r_wrist=(430, 200))
    points[5, 2] = .1
    assert gestures(points) == set()


def test_one_arm_out_other_down():
    assert gestures(person(l_elbow=(650, 400), l_wrist=(750, 405))) == {'left_out'}
    assert gestures(person(r_elbow=(350, 400), r_wrist=(250, 405))) == {'right_out'}


def test_both_out_is_not_one_out():
    found = gestures(person(l_elbow=(650, 400), r_elbow=(350, 400),
                            l_wrist=(750, 405), r_wrist=(250, 405)))
    assert 'left_out' not in found and 'right_out' not in found


def test_high_five():
    # Measured from a real high five at 5 m (shoulders 88 px apart).
    assert gestures(person(l_elbow=(600, 410), l_wrist=(585, 330))) == {'left_high_five'}
    assert gestures(person(r_elbow=(400, 410), r_wrist=(415, 330))) == {'right_high_five'}


def test_scratching_head_is_not_high_five():
    assert gestures(person(l_elbow=(600, 400), l_wrist=(520, 300))) == set()
