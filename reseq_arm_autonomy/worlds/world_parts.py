"""SDF pieces and textures for the dexterity world.

A small copy of the helpers in reseq_traction_autonomy/worlds/world_parts.py: the two
packages do not import each other.
"""

import math
import random
from pathlib import Path

from PIL import Image, ImageDraw, ImageFilter, ImageFont

HERE = Path(__file__).resolve().parent
TEXTURES = HERE / 'textures'
FONT_PATHS = (
    '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
    '/System/Library/Fonts/Supplemental/Arial Bold.ttf',
)
WALL_HEIGHT = 1.2
WALL_THICKNESS = 0.1
PANEL_WIDTH = 1.22  # one plywood sheet


def load_font(size):
    for path in FONT_PATHS:
        if Path(path).exists():
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


def tint(gray, base, scale):
    table = []
    for value in range(256):
        table.append(int(base + value * scale))
    return gray.point(table)


def make_wood_textures():
    TEXTURES.mkdir(exist_ok=True)
    rng = random.Random(7)
    grain = Image.effect_noise((32, 512), 40).resize((512, 512))
    grain = grain.filter(ImageFilter.GaussianBlur(2))
    plywood = Image.merge('RGB', [tint(grain, 150, 0.35), tint(grain, 112, 0.30),
                                  tint(grain, 70, 0.20)])
    plywood.save(TEXTURES / 'plywood.jpg', quality=88)
    osb = Image.new('RGB', (512, 512), (176, 140, 92))
    draw = ImageDraw.Draw(osb)
    for _ in range(900):
        x = rng.randint(-20, 512)
        y = rng.randint(-20, 512)
        w = rng.randint(20, 70)
        h = rng.randint(6, 18)
        tone = rng.randint(-35, 35)
        color = (176 + tone, 140 + tone, 92 + tone // 2)
        if rng.random() < 0.5:
            draw.rectangle([x, y, x + w, y + h], fill=color)
        else:
            draw.rectangle([x, y, x + h, y + w], fill=color)
    osb.filter(ImageFilter.GaussianBlur(0.8)).save(TEXTURES / 'osb_floor.jpg', quality=88)


def make_sign(name, letter):
    """A white square with a black letter and a thin border. Readable from 40 cm."""
    image = Image.new('RGB', (256, 256), (245, 245, 245))
    draw = ImageDraw.Draw(image)
    draw.rectangle([4, 4, 251, 251], outline=(0, 0, 0), width=6)
    draw.text((128, 132), letter, fill=(0, 0, 0), anchor='mm', font=load_font(190))
    image.save(TEXTURES / f'{name}.png')


def material(texture=None, color='0.8 0.8 0.8 1'):
    if texture is None:
        return (f'<material><ambient>{color}</ambient><diffuse>{color}</diffuse>'
                '<specular>0.1 0.1 0.1 1</specular></material>')
    return ('<material><diffuse>1 1 1 1</diffuse><specular>0.1 0.1 0.1 1</specular>'
            f'<pbr><metal><albedo_map>textures/{texture}</albedo_map>'
            '<roughness>0.9</roughness><metalness>0</metalness></metal></pbr></material>')


def box_visual(name, pose, size, mat):
    return (f'<visual name="{name}"><pose>{pose}</pose><geometry><box><size>{size}</size></box>'
            f'</geometry>{mat}</visual>')


def box_solid(name, pose, size, mat):
    """A box with a visual and a collision of the same size."""
    collision = (f'<collision name="{name}_collision"><pose>{pose}</pose><geometry><box>'
                 f'<size>{size}</size></box></geometry></collision>')
    return collision + box_visual(name, pose, size, mat)


def static_model(name, pose, body):
    return (f'<model name="{name}"><static>true</static><pose>{pose}</pose>'
            f'<link name="link">{body}</link></model>')


def wall_model(name, x1, y1, x2, y2, wall_material=None, height=WALL_HEIGHT):
    if wall_material is None:
        wall_material = material('plywood.jpg')
    length = math.hypot(x2 - x1, y2 - y1)
    yaw = math.atan2(y2 - y1, x2 - x1)
    cx = (x1 + x2) / 2
    cy = (y1 + y2) / 2
    body = (f'<collision name="collision"><geometry><box><size>{length:.3f} {WALL_THICKNESS} '
            f'{height}</size></box></geometry></collision>')
    panels = max(1, math.ceil(length / PANEL_WIDTH))
    width = length / panels
    for i in range(panels):
        offset = -length / 2 + width * (i + 0.5)
        body += box_visual(f'panel_{i}', f'{offset:.3f} 0 0 0 0 0',
                           f'{width - 0.01:.3f} {WALL_THICKNESS} {height}',
                           wall_material)
    return static_model(name, f'{cx:.3f} {cy:.3f} {height / 2} 0 0 {yaw:.4f}', body)


SYSTEMS = """
    <physics name="1ms" type="ignored">
      <max_step_size>0.01</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>"""

SCENE = """
    <scene>
      <ambient>0.55 0.55 0.55 1</ambient>
      <background>0.7 0.82 0.95 1</background>
      <shadows>true</shadows>
    </scene>"""

SUN = """
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>-3 0 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>0.4 0.2 -0.9</direction>
    </light>"""

GROUND = """
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><ambient>0.5 0.55 0.5 1</ambient><diffuse>0.5 0.55 0.5 1</diffuse></material>
        </visual>
      </link>
    </model>"""


def write_world(name, models, generator, scene=SCENE, sun=SUN, directory=HERE, file_name=None):
    """Write a world named <name> into directory with the shared plugins, light and ground.

    The file is <file_name>.world, or <name>.world when no file name is given.
    """
    world = '<?xml version="1.0"?>\n'
    world += f'<!-- Generated by {generator}; edit the script, not this file. -->\n'
    world += f'<sdf version="1.9">\n  <world name="{name}">'
    world += SYSTEMS + scene + sun + GROUND
    for model in models:
        world += '\n    ' + model
    world += '\n  </world>\n</sdf>\n'
    path = Path(directory) / f'{file_name or name}.world'
    path.write_text(world)
    print(f'wrote {path} with {len(models)} models')
    return path
