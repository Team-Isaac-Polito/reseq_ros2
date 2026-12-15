import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

WORLDS = Path(__file__).resolve().parents[1] / 'worlds'
sys.path.insert(0, str(WORLDS))

import generate_variants

from reseq_arm_autonomy import layout


def test_variants_are_valid_worlds_with_all_targets(tmp_path):
    (tmp_path / 'textures').mkdir()
    info = generate_variants.make_variant(3, 130, tmp_path)
    root = ET.parse(tmp_path / 'dexterity_v03.world').getroot()
    world = root.find('world')
    assert world.get('name') == 'dexterity'
    names = [model.get('name') for model in world.findall('model')]
    for target in layout.all_targets():
        assert target.name in names
    assert 'distractors' in names
    assert info['name'] == 'dexterity_v03'
    json.dumps(info)


def test_same_seed_gives_the_same_variant(tmp_path):
    (tmp_path / 'textures').mkdir()
    first = generate_variants.make_variant(0, 5, tmp_path)
    text = (tmp_path / 'dexterity_v00.world').read_text()
    second = generate_variants.make_variant(0, 5, tmp_path)
    assert first == second
    assert text == (tmp_path / 'dexterity_v00.world').read_text()


def test_light_stays_in_the_planned_ranges():
    import random

    for seed in range(30):
        light = generate_variants.light_parameters(random.Random(seed))
        assert -0.15 <= light['direction'][0] <= 0.8
        assert light['direction'][2] < -0.5
        assert 0.35 <= light['ambient'] <= 0.7
        assert max(light['sun_rgb']) <= 1.0


def test_distractors_keep_out_of_the_target_band():
    import random

    for seed in range(40):
        rng = random.Random(seed)
        text = generate_variants.distractor(rng, 0)
        pose = text.split('<pose>')[1].split('</pose>')[0].split()
        x, z = float(pose[0]), float(pose[2])
        on_floor = z < 0.1
        in_low_band = 0.11 <= z <= 0.24
        in_high_band = 0.84 <= z <= 1.11
        assert on_floor or in_low_band or in_high_band
        if not on_floor:
            assert x < layout.WALL_X
