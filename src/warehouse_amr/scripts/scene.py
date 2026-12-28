"""Generate the warehouse, its occupancy map, and opt-in Gazebo filming cameras."""

import math

import cv2
from PIL import Image, ImageDraw


WORLD = 'warehouse'
SPAWN = (0.0, 0.0, 0.0)
CARTS = {1: (1.45, 2.40, 0.0), 2: (3.85, 2.40, 0.0), 3: (2.80, -2.42, 0.0)}
ZONES = {'B': (10.15, -2.36, 0.0), 'C': (10.15, 2.20, 0.0)}
BARRIER = (6.70, -2.39, .64, .70)
TAG_SIZE = .16
TAG_OFFSET = .553
MAP = (-2.4, -4.65, 12.25, 4.65, .05)
WALLS = [
    (-2.20, 0, .20, 8.60),
    (12.00, 0, .20, 8.60),
    (4.90, 4.25, 14.40, .15),
    (4.90, -4.25, 14.40, .15),
]
RACKS = [(x, y, 2.26, .90) for x, y in ((5.10, .45), (7.60, .45), (6.55, 3.45))]

NAVY = (.055, .075, .110)
BLUE = (.065, .38, .56)
CYAN = (.15, .81, .90)
ORANGE = (.98, .36, .12)
GOLD = (.97, .68, .21)
STEEL = (.26, .34, .41)
FLOOR = (.24, .28, .32)
WHITE = (.90, .95, .97)
GLYPHS = {
    '0': ('01110', '11011', '10011', '10101', '11001', '11011', '01110'),
    '1': ('00100', '01100', '00100', '00100', '00100', '00100', '01110'),
    '2': ('01110', '10001', '00001', '00110', '01000', '10000', '11111'),
    '3': ('11110', '00001', '00001', '01110', '00001', '00001', '11110'),
    'A': ('01110', '10001', '10001', '11111', '10001', '10001', '10001'),
    'B': ('11110', '10001', '10001', '11110', '10001', '10001', '11110'),
    'C': ('01111', '10000', '10000', '10000', '10000', '10000', '01111'),
}


def values(items):
    return ' '.join(f'{item:.6g}' for item in items)


def box(name, xyz, size, color, collision=False, emit=0.0):
    pose = f'<pose>{values((*xyz, 0, 0, 0))}</pose>'
    geo = f'<geometry><box><size>{values(size)}</size></box></geometry>'
    rgb = values(color)
    material = (
        f'<ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse>'
        f'<specular>.22 .23 .25 1</specular><emissive>{values(c * emit for c in color)} 1</emissive>'
    )
    visual = f'<visual name="{name}">{pose}{geo}<material>{material}</material></visual>'
    if collision:
        visual += f'<collision name="{name}_solid">{pose}{geo}</collision>'
    return visual


def model(name, geometry, pose=(0, 0, 0, 0), static=True, link='structure', extra=''):
    x, y, z, yaw = pose
    inertial = '' if static else (
        '<inertial><pose>0 0 .45 0 0 0</pose><mass>7</mass>'
        '<inertia><ixx>.65</ixx><iyy>.80</iyy><izz>.87</izz></inertia></inertial>'
    )
    return (
        f'<model name="{name}"><static>{str(static).lower()}</static>'
        f'<pose>{x} {y} {z} 0 0 {yaw}</pose><link name="{link}">'
        f'{inertial}{geometry}</link>{extra}</model>'
    )


def dictionary():
    return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def tag(cargo):
    aruco = cv2.aruco
    if hasattr(aruco, 'generateImageMarker'):
        pixels = aruco.generateImageMarker(dictionary(), cargo, 6)
    else:
        pixels = aruco.drawMarker(dictionary(), cargo, 6)
    # Seen from the approach along +x. White backing provides the quiet zone.
    cell = TAG_SIZE / len(pixels)
    visuals = box('tag_white', (-TAG_OFFSET + .002, 0, .458), (.004, .204, .204), (1, 1, 1), emit=.35)
    for row, line in enumerate(pixels):
        for column, pixel in enumerate(line):
            if pixel == 0:
                y = (2.5 - column) * cell
                z = .458 + (2.5 - row) * cell
                visuals += box(f'tag_{row}_{column}', (-TAG_OFFSET - .001, y, z),
                               (.002, cell * 1.001, cell * 1.001), (.003, .003, .003))
    return visuals


def lettering(name, title, xyz, cell, color, vertical=False):
    """Paint legible bay IDs with thin geometry so they render in headless Gazebo."""
    result = ''
    length = 6 * len(title) - 1
    for symbol, letter in enumerate(title):
        for row, pattern in enumerate(GLYPHS[letter]):
            column = 0
            while column < len(pattern):
                if pattern[column] == '0':
                    column += 1
                    continue
                end = pattern.find('0', column)
                end = len(pattern) if end < 0 else end
                x = xyz[0] + (6 * symbol + (column + end) / 2 - length / 2) * cell
                offset = (3 - row) * cell
                length_x = (end - column - .04) * cell
                pos = (x, xyz[1], xyz[2] + offset) if vertical else (x, xyz[1] + offset, xyz[2])
                size = (length_x, .003, .96 * cell) if vertical else (length_x, .96 * cell, .002)
                result += box(f'{name}_{symbol}_{row}_{column}', pos, size, color, emit=.13)
                column = end
    return result


POSE_PUBLISHER = ('<plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">'
                  '<publish_link_pose>false</publish_link_pose><publish_model_pose>true</publish_model_pose>'
                  '<use_pose_vector_msg>true</use_pose_vector_msg><update_frequency>15</update_frequency></plugin>')


def cart(cargo, pose):
    color = {1: BLUE, 2: (.47, .55, .28), 3: ORANGE}[cargo]
    parts = box('pallet', (0, 0, .407), (1.07, .91, .073), NAVY, True)
    for side in (-1, 1):
        for end in (-1, 1):
            parts += box(f'leg_{end}_{side}', (.413 * end, .407 * side, .188),
                         (.075, .071, .376), STEEL, True)
            parts += box(f'foot_{end}_{side}', (.413 * end, .407 * side, .029),
                         (.116, .106, .052), NAVY, True)
        parts += box(f'end_trim_{side}', (.535 * side, 0, .424), (.017, .899, .033), color)
        parts += box(f'side_trim_{side}', (0, .458 * side, .418), (1.04, .011, .026), color)
        for x in (-.31, 0, .31):
            parts += box(f'skid_{side}_{x}', (x, .465 * side, .418), (.11, .01, .012), WHITE)
    for part, x, y, w, d, h in (
        ('crate_base', .056, 0, .77, .70, .31),
        ('top_a', -.12, .12, .35, .39, .19),
        ('top_b', .292, -.11, .24, .40, .14),
    ):
        base = .444 if part == 'crate_base' else .754
        parts += box(part, (x, y, base + h / 2), (w, d, h), color, True)
        parts += box(part + '_lid', (x, y, base + h - .008), (w + .02, d + .02, .029), NAVY)
        for side in (-1, 1):
            parts += box(f'{part}_rib_{side}', (x + side * w * .26, y - d / 2 - .003,
                                               base + h * .49), (.031, .016, h * .80), NAVY)
    parts += box('carrier_serial_panel', (.072, -.357, .625), (.231, .012, .145), NAVY)
    parts += lettering('serial', f'{cargo:02}', (.072, -.365, .625), .016, WHITE, vertical=True)
    parts += tag(cargo)
    return model(f'cart_{cargo}', parts, (pose[0], pose[1], 0, pose[2]), False, 'deck', POSE_PUBLISHER)


def rack(index, x, y, w, d):
    parts = box('scan_plinth', (0, 0, .18), (w, d, .36), NAVY, True)
    for side in (-1, 1):
        for end in (-1, 1):
            parts += box(f'post_{side}_{end}', (end * (w / 2 - .04), side * .40, 1.19),
                         (.075, .075, 2.38), BLUE, True)
    for level, z in enumerate((.39, .98, 1.59, 2.22)):
        parts += box(f'shelf_{level}', (0, 0, z), (w, d, .068), STEEL, True)
        for side in (-1, 1):
            parts += box(f'beam_{level}_{side}', (0, side * .447, z), (w, .037, .065), ORANGE)
        if level == 3:
            continue
        for slot, pos in enumerate((-.71, -.02, .66)):
            color = (.49, .31, .17) if (index + slot + level) % 3 else BLUE
            height = .30 + .045 * ((level + slot) % 4)
            parts += box(f'bin_{level}_{slot}', (pos, 0, z + .04 + height / 2),
                         (.49, .60, height), color, True)
            parts += box(f'label_{level}_{slot}', (pos + .08, -.303, z + .13), (.17, .008, .053), WHITE)
    return model(f'rack_{index}', parts, (x, y, 0, 0))


def floor_bay(name, x, y, title, accent):
    parts = box('mat', (0, 0, .001), (1.51, 1.32, .003), (.085, .15, .19))
    parts += lettering(name, title, (.04, 0, .0045), .093 if len(title) == 1 else .081, accent)
    for side in (-1, 1):
        parts += box(f'sideline_{side}', (0, side * .658, .003), (1.52, .033, .003), accent, emit=.13)
        for end in (-1, 1):
            parts += box(f'tip_{side}_{end}', (end * .755, side * .49, .003),
                         (.033, .36, .003), accent, emit=.13)
    return model(name, parts, (x, y, 0, 0))


def charge_dock():
    parts = box('terminal', (-.61, 0, .21), (.18, .49, .42), NAVY, True)
    parts += box('header', (-.611, 0, .421), (.195, .51, .030), CYAN, emit=.25)
    for side in (-1, 1):
        parts += box(f'rail_{side}', (-.052, side * .352, .028), (.95, .043, .055), STEEL)
        parts += box(f'rail_lamp_{side}', (-.049, side * .352, .056), (.80, .018, .006), CYAN, emit=.46)
        parts += box(f'pad_{side}', (-.506, side * .123, .135), (.013, .06, .048), GOLD)
    return model('charge_terminal', parts)


def obstacle_sdf():
    _, _, w, d = BARRIER
    parts = box('cart_body', (0, 0, .268), (w, d, .34), ORANGE, True)
    parts += box('cart_base', (0, 0, .11), (w + .04, d + .04, .11), NAVY, True)
    parts += box('cart_lid', (0, 0, .446), (w + .02, d + .02, .028), NAVY)
    for side in (-1, 1):
        for strip in (-1, 0, 1):
            parts += box(f'reflector_{side}_{strip}', (side * (w / 2 + .004), strip * .17, .31),
                         (.012, .075, .080), GOLD, emit=.20)
    return '<sdf version="1.10">' + model('unexpected_cart', parts, extra=POSE_PUBLISHER) + '</sdf>'


def camera_pose(position, target):
    dx, dy, dz = [end - start for start, end in zip(position, target)]
    return (*position, 0, math.atan2(-dz, math.hypot(dx, dy)), math.atan2(dy, dx))


CAMERAS = {
    'wide': ((1.85, -7.0, 6.35), (5.0, -.55, .25), 1.25),
    'pickup': ((.82, -3.84, .93), (2.44, -2.38, .40), .87),
    'drop': ((8.45, -3.80, 1.07), (9.94, -2.05, .40), .94),
    'dock': ((1.90, -1.32, .65), (-.03, 0, .23), .95),
}


def cameras():
    result = ''
    for name, (position, target, fov) in CAMERAS.items():
        sensor = (
            f'<sensor name="{name}" type="camera"><topic>/film/{name}</topic>'
            '<always_on>false</always_on><update_rate>24</update_rate><camera>'
            f'<horizontal_fov>{fov}</horizontal_fov>'
            '<image><width>1280</width><height>720</height><format>R8G8B8</format></image>'
            '<clip><near>.05</near><far>40</far></clip></camera></sensor>'
        )
        pose = values(camera_pose(position, target))
        result += (f'<model name="camera_{name}"><static>true</static><pose>{pose}</pose>'
                   f'<link name="optics">{sensor}</link></model>')
    return result


def make_world(shadows=False, film=False):
    objects = box('foundation', (4.9, 0, -.07), (20, 14, .14), FLOOR, True)
    for index, (x, y, w, d) in enumerate(WALLS):
        height = (.94, 2.78, 2.78, .35)[index]
        objects += box(f'wall_{index}', (x, y, height / 2), (w, d, height), STEEL, True)
        objects += box(f'rim_{index}', (x, y, height + .014), (w + .03, d + .03, .028), NAVY)
    for index in range(7):
        x = -.7 + index * 1.94
        objects += box(f'north_post_{index}', (x, 4.10, 1.41), (.13, .13, 2.82), NAVY)
        objects += box(f'north_panel_{index}', (x, 4.165, 1.76), (1.52, .027, .79), BLUE)
        for sign in (-1, 1):
            objects += box(f'joint_{index}_{sign}', (x, sign * 2.05, .0009),
                           (.013, 4.02, .001), (.185, .22, .25))
    for index in range(32):
        x = -1.8 + index * .42
        objects += box(f'lane_{index}', (x, -1.28, .002), (.25, .026, .003), GOLD, emit=.10)
        objects += box(f'edge_{index}', (x, -3.83, .002), (.25, .029, .003), GOLD, emit=.10)
    objects += box('aisle_panel', (5.48, 4.126, 2.03), (1.89, .04, .85), NAVY)
    objects += lettering('aisle_id', 'A01', (5.48, 4.103, 2.03), .081, CYAN, vertical=True)
    warehouse = model('warehouse_shell', objects)
    warehouse += ''.join(rack(index, *spec) for index, spec in enumerate(RACKS))
    warehouse += ''.join(cart(cargo, pose) for cargo, pose in CARTS.items())
    warehouse += floor_bay('charge_bay', 0, 0, '01', CYAN)
    warehouse += charge_dock()
    for zone, (x, y, _) in ZONES.items():
        warehouse += floor_bay('zone_' + zone, x, y, zone, CYAN)
    for cargo, (x, y, _) in CARTS.items():
        warehouse += floor_bay(f'pickup_{cargo}', x, y, str(cargo), GOLD)
    if film:
        warehouse += cameras()
    return f'''<?xml version="1.0"?>
<sdf version="1.10">
  <world name="{WORLD}">
    <physics name="warehouse_physics" type="dart">
      <max_step_size>.004</max_step_size><real_time_factor>1</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene><ambient>.60 .62 .68 1</ambient><background>.075 .10 .14 1</background>
      <grid>false</grid><shadows>{str(shadows).lower()}</shadows></scene>
    <light name="key" type="directional"><pose>0 0 8 0 0 0</pose>
      <cast_shadows>{str(shadows).lower()}</cast_shadows><diffuse>.85 .88 .98 1</diffuse>
      <specular>.38 .40 .46 1</specular><direction>-.36 .28 -.88</direction>
    </light>
    <light name="fill" type="directional"><cast_shadows>false</cast_shadows>
      <diffuse>.32 .36 .47 1</diffuse><direction>.24 -.65 -.72</direction>
    </light>
    {warehouse}
  </world>
</sdf>
'''


def make_map(directory):
    min_x, min_y, max_x, max_y, resolution = MAP
    width = math.ceil((max_x - min_x) / resolution)
    height = math.ceil((max_y - min_y) / resolution)
    image = Image.new('L', (width, height), 254)
    draw = ImageDraw.Draw(image)
    fixed = [*WALLS, *RACKS, (-.61, 0.0, .18, .49)]
    for x, y, w, d in fixed:
        draw.rectangle((
            round((x - w / 2 - min_x) / resolution), height - 1 - round((y + d / 2 - min_y) / resolution),
            round((x + w / 2 - min_x) / resolution), height - 1 - round((y - d / 2 - min_y) / resolution),
        ), fill=0)
    image.save(directory / 'warehouse.pgm')
    result = directory / 'warehouse.yaml'
    result.write_text(
        f'image: warehouse.pgm\nmode: trinary\nresolution: {resolution}\n'
        f'origin: [{min_x}, {min_y}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n',
        encoding='ascii')
    return result
