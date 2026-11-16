"""A smoke test: ``python -m irongeometryconverter``.

Builds a box in a sandboxed world, measures it, and checks the answer. If this
prints a version and a volume of 6000, the library is loadable and the binding
is wired correctly — which is the first thing to establish when a host plugin
will not start.
"""

import sys

from . import World, version


def main() -> int:
    print(f"IronGeometryConverter {version()}")
    with World(sandboxed=True) as world:
        operations = world.operations()
        print(f"{len(operations)} operations available")

        world.add_primitive(shape="box", size=[10, 20, 30])
        measured = world.measure(mesh=world.mesh_ids()[0])
        volume = measured["data"]["volume"]
        print(f"a 10 x 20 x 30 box measures {volume}")

        if abs(volume - 6000.0) > 1e-9:
            print("that is the wrong answer", file=sys.stderr)
            return 1

        if world.invariants():
            print("the document broke its own invariants", file=sys.stderr)
            return 1

    print("ok")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
