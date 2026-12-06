"""Resolve the exported model's mesh paths for a standalone Gazebo run."""

import argparse
from pathlib import Path
from xml.etree import ElementTree as ET


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="path for a new .urdf file")
    options = parser.parse_args()
    if options.output.suffix.lower() != ".urdf":
        parser.error("output must end in .urdf")

    directory = Path(__file__).resolve().parent
    source = directory / "urdf" / "car.urdf"
    ET.register_namespace("gz", "http://gazebosim.org/schema")
    robot = ET.parse(source)
    package_prefix = "package://car_lift_description/"
    for mesh in robot.iter("mesh"):
        filename = mesh.attrib["filename"]
        if not filename.startswith(package_prefix):
            raise ValueError(f"Unexpected mesh URI: {filename}")
        asset = (directory / filename.removeprefix(package_prefix)).resolve(strict=True)
        mesh.set("filename", asset.as_uri())
    with options.output.open("xb") as output:
        robot.write(output, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    main()
