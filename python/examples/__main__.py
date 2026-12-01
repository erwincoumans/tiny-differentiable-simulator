"""python -m pytinydiffsim_examples: the examples, the first line of each one's description, and what it needs."""

import ast
import os
import sys

# beyond pytinydiffsim, pytinyopengl3 and numpy (pip install "pytinydiffsim[examples]" adds Pillow and PyOpenGL)
NEEDS = {"meshcat": "meshcat", "pybullet": "pybullet", "pybullet_data": "pybullet", "pybullet_utils": "pybullet",
         "torch": "torch", "warp": "warp-lang", "imgui": "imgui", "PIL": "pillow", "OpenGL": "PyOpenGL"}


def describe(path):
    source = open(path, encoding="utf-8", errors="replace").read()
    try:
        tree = ast.parse(source)
    except SyntaxError:
        return "", []
    doc = (ast.get_docstring(tree) or "").strip().split("\n")[0]
    needs = set()
    for node in ast.walk(tree):
        names = []
        if isinstance(node, ast.Import):
            names = [a.name for a in node.names]
        elif isinstance(node, ast.ImportFrom) and node.module and not node.level:
            names = [node.module]
        for name in names:
            top = name.split(".")[0]
            if top in NEEDS:
                needs.add(NEEDS[top])
    return doc, sorted(needs)


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    helpers = {"__init__", "__main__", "tds_data", "meshcat_utils_dp", "meshcat_utils_pb", "urdf_utils_pb"}
    print("pytinydiffsim examples: python -m pytinydiffsim_examples.<name> [--help]\n")
    for f in sorted(os.listdir(here)):
        name, ext = os.path.splitext(f)
        if ext != ".py" or name in helpers:
            continue
        doc, needs = describe(os.path.join(here, f))
        extra = f"   (needs {', '.join(needs)})" if needs else ""
        print(f"  {name:32s} {doc[:70]}{extra}")
    print("\nThe path tracer: tinyopengl3-pathtracer (pathtracer_casual_effects), tinyopengl3-pathtracer-hello")
    return 0


if __name__ == "__main__":
    sys.exit(main())
