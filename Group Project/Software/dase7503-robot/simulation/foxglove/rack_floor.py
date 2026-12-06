"""Add painted rack footprints to the field visuals in a generated Gazebo world."""

from math import atan2, cos, hypot, pi, sin
import xml.etree.ElementTree as ET


# Stroke paths for flat letters, in a normalized square.
LETTERS = {
    'A': (((.07, 0), (.5, 1), (.93, 0)), ((.25, .40), (.75, .40))),
    'B': (((.13, 0), (.13, 1), (.64, 1), (.88, .82), (.88, .67), (.64, .51),
           (.13, .51)), ((.64, .51), (.92, .34), (.92, .17), (.67, 0), (.13, 0))),
    'C': (((.92, .87), (.69, 1), (.37, 1), (.12, .76), (.12, .24), (.37, 0),
           (.69, 0), (.92, .13)),),
    'D': (((.12, 0), (.12, 1), (.56, 1), (.89, .77), (.89, .23), (.56, 0), (.12, 0)),),
}

PAD = '0.68 0.26 0.17 1'
INK = '0.99 0.97 0.90 1'


def numbers(element, path):
    return tuple(map(float, element.findtext(path).split()))


def add_paint(link, name, pose, dimensions, color):
    visual = ET.SubElement(link, 'visual', name=name)
    ET.SubElement(visual, 'pose').text = ' '.join(f'{value:.9g}' for value in pose)
    ET.SubElement(visual, 'cast_shadows').text = 'false'
    geometry = ET.SubElement(visual, 'geometry')
    box = ET.SubElement(geometry, 'box')
    ET.SubElement(box, 'size').text = ' '.join(f'{value:.9g}' for value in dimensions)
    material = ET.SubElement(visual, 'material')
    for channel in ('ambient', 'diffuse'):
        ET.SubElement(material, channel).text = color


def rack_footprint(rack):
    feet = [foot for foot in rack.findall('link/visual') if foot.get('name').endswith('_foot')]
    if len(feet) != 4:
        raise ValueError(f"Expected four feet for {rack.get('name')}")
    edges = []
    for foot in feet:
        x, y, _, _, _, _ = numbers(foot, 'pose')
        width, length, _ = numbers(foot, 'geometry/box/size')
        edges.append((x - width / 2, x + width / 2, y - length / 2, y + length / 2))
    left, right, front, back = zip(*edges)
    return min(left), max(right), min(front), max(back)


def add_letter(link, letter, cx, cy, floor_z, rack_yaw):
    # Read from the start side of the field, along the rack's approach axis.
    yaw = rack_yaw + pi / 2
    paths = LETTERS[letter]
    xs, ys = zip(*(point for path in paths for point in path))
    center_x = (min(xs) + max(xs)) / 2
    center_y = (min(ys) + max(ys)) / 2
    index = 0
    for path in paths:
        for (x1, y1), (x2, y2) in zip(path, path[1:]):
            dx, dy = (x2 - x1) * .066, (y2 - y1) * .069
            mx = ((x1 + x2) / 2 - center_x) * .066
            my = ((y1 + y2) / 2 - center_y) * .069
            x = cx + cos(yaw) * mx - sin(yaw) * my
            y = cy + sin(yaw) * mx + cos(yaw) * my
            add_paint(link, f'rack_letter_{letter}_{index}', (x, y, floor_z + .0011, 0, 0, yaw + atan2(dy, dx)),
                      (hypot(dx, dy) + .008, .008, .0003), INK)
            index += 1


def add_rack_floor_marks(world_file):
    tree = ET.parse(world_file, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    world = tree.find('world')
    field = world.find("model[@name='field']/link[@name='body']")
    floor = field.find("visual[@name='floor']")
    floor_z = numbers(floor, 'pose')[2] + numbers(floor, 'geometry/box/size')[2] / 2
    for letter in LETTERS:
        rack = world.find(f"model[@name='rack_{letter}']")
        rx, ry, _, _, _, yaw = numbers(rack, 'pose')
        x1, x2, y1, y2 = rack_footprint(rack)
        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
        x, y = rx + cos(yaw) * cx - sin(yaw) * cy, ry + sin(yaw) * cx + cos(yaw) * cy
        add_paint(field, f'rack_floor_{letter}', (x, y, floor_z + .0005, 0, 0, yaw),
                  (x2 - x1, y2 - y1, .0004), PAD)
        add_letter(field, letter, x, y, floor_z, yaw)
    tree.write(world_file, encoding='utf-8', xml_declaration=True)
