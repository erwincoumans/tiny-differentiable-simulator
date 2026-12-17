"""tiny-differentiable-simulator's Python examples (python/examples), which pip installs as pytinydiffsim_examples.

    python -m pytinydiffsim_examples                       # the examples, and what each needs
    python -m pytinydiffsim_examples.pathtracer_demo       # one of them
    tinyopengl3-pathtracer                                 # Cornell Box 2026 and the other scenes
    tinyopengl3-tour tour.mp4                              # record the 4K Cornell camera tour with FFmpeg

They also run as scripts from a checkout (cd python/examples; python render_gl.py). Data files come from the
checkout's data folder or, installed, from pytinydiffsim_data (tds_data.py).
"""

import os
import sys

# The examples import each other as top-level modules (import meshcat_utils_dp), as scripts in this folder do.
_here = os.path.dirname(os.path.abspath(__file__))
if _here not in sys.path:
    sys.path.append(_here)
