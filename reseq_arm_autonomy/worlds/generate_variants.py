"""Generate randomized variants of the dexterity world for fine-tuning data.

Each variant keeps the layout (wall, rail, pipes, panels) and changes the look: light
direction, colour and strength, colours and textures of wall, floor, pipes, panels and
rail, and a few visual-only distractor boxes (no collision, away from the targets).
The Gazebo world name stays "dexterity", so arm_eval and arm_generate work unchanged.

Usage: python3 generate_variants.py --out ~/arm_worlds --count 12 --seed 100
Writes dexterity_v00.world ... , a textures folder and variants.json (the parameters).
"""

import argparse
import colorsys
import json
import random
import sys
from pathlib import Path

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from generate_dexterity import floor, inspect_pipe, rail, touch_panel, wall
from world_parts import TEXTURES, box_visual, material, write_world

from reseq_arm_autonomy import layout

SURFACE_KINDS = ('plywood', 'flat', 'noise', 'grid', 'stripes')
SIZE = 256
# Distractors on the wall stay out of the band where the targets and the camera view are.
LOW_BAND_Z = (0.12, 0.23)
HIGH_BAND_Z = (0.85, 1.10)


def random_color(rng, value_range=(0.3, 0.95)):
    """A random RGB colour (0 to 1 floats) with any hue and moderate saturation."""
    hue = rng.random()
    saturation = rng.uniform(0.0, 0.8)
    value = rng.uniform(*value_range)
    return colorsys.hsv_to_rgb(hue, saturation, value)


def color_text(rgb):
    return f'{rgb[0]:.3f} {rgb[1]:.3f} {rgb[2]:.3f} 1'


def make_surface_texture(path, base, kind, seed):
    """A 256x256 texture in the base colour with noise, grid lines or stripes."""
    rng = np.random.default_rng(seed)
    pixels = np.ones((SIZE, SIZE, 3)) * np.array(base)
    pixels = pixels * (1.0 + rng.normal(0.0, 0.08, (SIZE, SIZE, 1)))
    if kind == 'grid':
        pixels[::64, :, :] *= 0.55
        pixels[:, ::64, :] *= 0.55
    if kind == 'stripes':
        pixels[::32, :, :] *= 0.7
    image = Image.fromarray((np.clip(pixels, 0.0, 1.0) * 255).astype(np.uint8))
    image.save(path, quality=90)


def surface(rng, out, name, seed):
    """A material for the wall or floor, and its description for the parameter file."""
    kind = rng.choice(SURFACE_KINDS)
    base = random_color(rng, (0.35, 0.9))
    if kind == 'plywood':
        return None, {'kind': 'default'}
    if kind == 'flat':
        return material(color=color_text(base)), {'kind': 'flat', 'color': list(base)}
    texture = f'{name}_{seed}.jpg'
    make_surface_texture(out / 'textures' / texture, base, kind, seed)
    return material(texture), {'kind': kind, 'color': list(base)}


def light_parameters(rng):
    """Sun direction, sun colour and ambient level for one variant."""
    direction = (rng.uniform(-0.15, 0.8), rng.uniform(-0.6, 0.6), rng.uniform(-1.0, -0.6))
    tint = [rng.uniform(0.85, 1.0), rng.uniform(0.85, 1.0), rng.uniform(0.85, 1.0)]
    strength = rng.uniform(0.4, 1.1)
    ambient = rng.uniform(0.35, 0.7)
    # Gazebo refuses colour values above 1.
    sun_rgb = [min(1.0, strength * c) for c in tint]
    return {'direction': direction, 'sun_rgb': sun_rgb, 'ambient': ambient}


def scene_text(light):
    ambient = light['ambient']
    return f"""
    <scene>
      <ambient>{ambient:.3f} {ambient:.3f} {ambient:.3f} 1</ambient>
      <background>0.7 0.82 0.95 1</background>
      <shadows>true</shadows>
    </scene>"""


def sun_text(light):
    direction = light['direction']
    rgb = light['sun_rgb']
    return f"""
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>-3 0 10 0 0 0</pose>
      <diffuse>{rgb[0]:.3f} {rgb[1]:.3f} {rgb[2]:.3f} 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>{direction[0]:.3f} {direction[1]:.3f} {direction[2]:.3f}</direction>
    </light>"""


def distractor(rng, index):
    """A visual-only box on the wall (above or below the target band) or on the floor."""
    color = color_text(random_color(rng))
    mat = material(color=color)
    place = rng.choice(('wall_low', 'wall_high', 'floor'))
    y = rng.uniform(-1.2, 1.2)
    if place == 'floor':
        height = rng.uniform(0.04, 0.12)
        size = (rng.uniform(0.04, 0.12), rng.uniform(0.04, 0.12), height)
        pose = (rng.uniform(0.35, 0.60), y, height / 2)
    else:
        size = (rng.uniform(0.02, 0.05), rng.uniform(0.04, 0.12), rng.uniform(0.04, 0.10))
        band = LOW_BAND_Z if place == 'wall_low' else HIGH_BAND_Z
        pose = (layout.WALL_X - size[0] / 2, y, rng.uniform(*band))
    pose_text = f'{pose[0]:.3f} {y:.3f} {pose[2]:.3f} 0 0 0'
    size_text = f'{size[0]:.3f} {size[1]:.3f} {size[2]:.3f}'
    return box_visual(f'distractor_{index}', pose_text, size_text, mat)


def distractor_model(rng):
    count = rng.randint(3, 7)
    body = ''
    for index in range(count):
        body += distractor(rng, index)
    return ('<model name="distractors"><static>true</static><pose>0 0 0 0 0 0</pose>'
            f'<link name="link">{body}</link></model>'), count


def make_variant(index, seed, out):
    """Write one variant world. Returns its parameters."""
    rng = random.Random(seed)
    wall_material, wall_info = surface(rng, out, 'wall', seed)
    floor_material, floor_info = surface(rng, out, 'floor', seed + 1)
    pipe = color_text(random_color(rng))
    panel = color_text(random_color(rng))
    beam = color_text(random_color(rng))
    light = light_parameters(rng)
    distractors, count = distractor_model(rng)
    models = [floor(floor_material), wall(wall_material), rail(beam), distractors]
    for target in layout.inspect_targets():
        models.append(inspect_pipe(target, f'sign_{target.sign}.png', pipe))
    for target in layout.touch_targets():
        models.append(touch_panel(target, panel))
    name = f'dexterity_v{index:02d}'
    write_world('dexterity', models, 'generate_variants.py', scene_text(light), sun_text(light),
                directory=out, file_name=name)
    return {'name': name, 'seed': seed, 'wall': wall_info, 'floor': floor_info,
            'pipe_color': pipe, 'panel_color': panel, 'rail_color': beam, 'light': light,
            'distractors': count}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True)
    parser.add_argument('--count', type=int, default=12)
    parser.add_argument('--seed', type=int, default=100)
    args = parser.parse_args()
    out = Path(args.out).expanduser()
    (out / 'textures').mkdir(parents=True, exist_ok=True)
    for source in TEXTURES.iterdir():
        if source.suffix in ('.jpg', '.png'):
            (out / 'textures' / source.name).write_bytes(source.read_bytes())
    variants = []
    for index in range(args.count):
        variants.append(make_variant(index, args.seed + 10 * index, out))
    (out / 'variants.json').write_text(json.dumps(variants, indent=2))


if __name__ == '__main__':
    main()
