from pathlib import Path

from reseq_arm_autonomy import layout

WORLD = Path(__file__).resolve().parents[1] / 'worlds' / 'dexterity.world'


def test_world_has_every_target():
    text = WORLD.read_text()
    for target in layout.all_targets():
        assert f'<model name="{target.name}">' in text


def test_world_wall_face_is_at_the_layout_distance():
    text = WORLD.read_text()
    # The wall is 0.1 m thick; its centre is half a thickness behind the face.
    assert f'<pose>{layout.WALL_X + 0.05:.3f} ' in text


def test_rail_height_is_sixty_centimetres():
    assert layout.RAIL_HEIGHT == 0.60


def test_inspect_targets_face_the_robot_and_sit_on_the_rail():
    for target in layout.inspect_targets():
        assert tuple(target.axis) == (-1.0, 0.0, 0.0)
        assert target.position[2] == layout.RAIL_HEIGHT
        assert layout.sign_center(target)[0] > target.position[0]
