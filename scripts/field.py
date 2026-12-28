"""Populate the Baylands field using Gazebo Transport, independently of PX4."""
import argparse
import os
import sys
from math import radians
from time import monotonic, sleep

# Gazebo's Ubuntu bindings live outside isolated virtual environments.
if __name__ == "__main__" and sys.prefix != sys.base_prefix:
    os.execv("/usr/bin/python3", ["/usr/bin/python3", "-s", *sys.argv])

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.scene_pb2 import Scene
from gz.transport13 import Node

# Fixed world coordinates in metres. The stock X500 starts facing +X.
GROUND = -0.33
FIELD = {
    # name: (Fuel model, x, y, yaw in degrees)
    "field_car_1": ("hatchback", 12, 5, -65),
    "field_car_2": ("pickup", 17, 0, 80),
    "field_car_3": ("suv", 13, -5, 140),
    "field_person_1": ("standing%20person", 7, 2, 180),
    "field_person_2": ("standing%20person", 9, 0.7, 150),
    "field_person_3": ("standing%20person", 8, -2, 210),
    "field_person_4": ("standing%20person", 10, -5.2, 120),
}


def factory(name):
    model, x, y, yaw = FIELD[name]
    uri = f"https://fuel.gazebosim.org/1.0/openrobotics/models/{model}"
    sdf = f"""<sdf version="1.9"><include>
      <uri>{uri}</uri><name>{name}</name><static>true</static>
      <pose>{x} {y} {GROUND} 0 0 {radians(yaw)}</pose>
    </include></sdf>"""
    return EntityFactory(name=name, sdf=sdf, allow_renaming=False)


def call(node, service, request, response=Boolean):
    ok, result = node.request("/world/baylands/" + service, request,
                              type(request), response, 5000)
    if not ok or (response is Boolean and not result.data):
        raise SystemExit(f"{service} failed. Check Baylands is playing and Fuel is available.")
    return result


def present(node):
    scene = call(node, "scene/info", Empty(), Scene)
    return {m.name: m.id for m in scene.model if m.name in FIELD}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["spawn", "clear", "status"],
                        default="spawn", nargs="?")
    action = parser.parse_args().action
    node = Node()
    current = present(node)
    if action == "status":
        print(f"{len(current)}/{len(FIELD)} present", *sorted(current))
        return
    spawn = action == "spawn"
    for name in FIELD:
        if spawn and name not in current:
            call(node, "create", factory(name))
        elif not spawn and name in current:
            call(node, "remove", Entity(id=current[name], type=Entity.MODEL))
    expected = set(FIELD) if spawn else set()
    deadline = monotonic() + 90
    while set(current) != expected:
        if monotonic() > deadline:
            raise SystemExit(f"Check Gazebo logs for {sorted(expected ^ set(current))}")
        sleep(0.3)
        current = present(node)
    print(f"Verified {len(current)}/{len(FIELD)} field models in Baylands.")


if __name__ == "__main__":
    main()
