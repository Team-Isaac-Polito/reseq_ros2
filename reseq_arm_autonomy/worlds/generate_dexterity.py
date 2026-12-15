"""Generate dexterity.world: a wall with a linear rail at 60 cm, Inspect pipes and Touch holes.

Sizes and positions come from reseq_arm_autonomy/layout.py (assumptions, see the README).
The robot spawns near the origin facing +X. The wall is in front of it.

Run it from this directory after changing the layout:  python3 generate_dexterity.py
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from world_parts import (
    WALL_THICKNESS,
    box_solid,
    box_visual,
    make_sign,
    make_wood_textures,
    material,
    static_model,
    wall_model,
    write_world,
)

from reseq_arm_autonomy import layout

PIPE_COLOR = '0.35 0.37 0.40 1'
PANEL_COLOR = '0.25 0.45 0.75 1'
RAIL_COLOR = '0.62 0.48 0.30 1'
RAIL_THICKNESS = 0.04
# Boxes of a thin pipe are cut this much shorter so they do not flicker where they meet.
TRIM = 0.002


def wall(wall_material=None):
    center_x = layout.WALL_X + WALL_THICKNESS / 2
    half = layout.WALL_HALF_WIDTH
    return wall_model('wall', center_x, -half, center_x, half, wall_material)


def floor(floor_material=None):
    if floor_material is None:
        floor_material = material('osb_floor.jpg')
    body = ''
    for i in range(2):
        for j in range(5):
            x = -0.6 + 1.2 * i
            y = 1.2 * (j - 2)
            body += box_visual(f'tile_{i}_{j}', f'{x:.2f} {y:.2f} 0.001 0 0 0', '1.2 1.2 0.002',
                               floor_material)
    return static_model('floor', '0 0 0 0 0 0', body)


def rail(color=RAIL_COLOR):
    """A wooden beam on the wall under the targets."""
    x = layout.WALL_X - RAIL_THICKNESS / 2
    z = layout.RAIL_HEIGHT - 0.075
    size = f'{RAIL_THICKNESS} {2 * layout.WALL_HALF_WIDTH - 0.1} 0.04'
    body = box_solid('beam', '0 0 0 0 0 0', size, material(color=color))
    return static_model('rail', f'{x:.3f} 0 {z:.3f} 0 0 0', body)


def inspect_pipe(target, texture, color=PIPE_COLOR):
    """A square tube along X with a sign at the wall end."""
    inner = layout.PIPE_INNER
    wall = layout.PIPE_WALL
    outer = inner + 2 * wall
    length = layout.PIPE_LENGTH - TRIM
    mat = material(color=color)
    centre_x = layout.WALL_X - layout.PIPE_LENGTH / 2
    offset = inner / 2 + wall / 2
    body = box_solid('top', f'0 0 {offset} 0 0 0', f'{length} {outer} {wall}', mat)
    body += box_solid('bottom', f'0 0 {-offset} 0 0 0', f'{length} {outer} {wall}', mat)
    body += box_solid('left', f'0 {offset} 0 0 0 0', f'{length} {wall} {inner}', mat)
    body += box_solid('right', f'0 {-offset} 0 0 0 0', f'{length} {wall} {inner}', mat)
    sign_x = layout.WALL_X - centre_x - 0.002
    size = f'0.002 {layout.SIGN_SIZE} {layout.SIGN_SIZE}'
    body += box_visual('sign', f'{sign_x:.4f} 0 0 0 0 0', size, material(texture))
    pose = f'{centre_x:.4f} {target.position[1]:.4f} {layout.RAIL_HEIGHT:.4f} 0 0 0'
    return static_model(target.name, pose, body)


def touch_panel(target, color=PANEL_COLOR):
    """A panel with a square hole in the middle (the shaft is 6 mm, the hole is 20 mm)."""
    size = layout.PANEL_SIZE
    thick = layout.PANEL_THICKNESS
    hole = layout.HOLE_DIAMETER
    side = (size - hole) / 2
    mat = material(color=color)
    off = hole / 2 + side / 2
    body = box_solid('top', f'0 0 {off} 0 0 0', f'{thick} {size} {side}', mat)
    body += box_solid('bottom', f'0 0 {-off} 0 0 0', f'{thick} {size} {side}', mat)
    body += box_solid('left', f'0 {off} 0 0 0 0', f'{thick} {side} {hole}', mat)
    body += box_solid('right', f'0 {-off} 0 0 0 0', f'{thick} {side} {hole}', mat)
    centre_x = layout.WALL_X - thick / 2
    pose = f'{centre_x:.4f} {target.position[1]:.4f} {layout.TOUCH_HEIGHT:.4f} 0 0 0'
    return static_model(target.name, pose, body)


def main():
    make_wood_textures()
    models = [floor(), wall(), rail()]
    for target in layout.inspect_targets():
        texture = f'sign_{target.sign}'
        make_sign(texture, target.sign)
        models.append(inspect_pipe(target, f'{texture}.png'))
    for target in layout.touch_targets():
        models.append(touch_panel(target))
    write_world('dexterity', models, 'generate_dexterity.py')


if __name__ == '__main__':
    main()
