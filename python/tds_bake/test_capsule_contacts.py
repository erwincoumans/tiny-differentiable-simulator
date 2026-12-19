"""Checks capsule-capsule contacts (src/contact_point.hpp) through baked
kernels: a capsule lying along another on the ground rests on it, and a
capsule across two parallel capsules (a stable crossing) rests on both, at the
heights the radii give, with finite states, on the CPU and (when there is a
GPU) with CUDA.

  python -m tds_bake.test_capsule_contacts      (or python -m unittest)
"""

import math
import unittest

import numpy as np

import tds_bake

RA, LA, RB = 0.05, 0.4, 0.03
S = math.sin(math.pi / 4)
ALONG_X = (0., S, 0., S)          # the capsule's z axis along x
ALONG_Y = (-S, 0., 0., S)         # along y


def backends():
  out = ["cpu"]
  try:
    import torch
    if torch.cuda.is_available():
      out.append("cuda")
  except ImportError:
    pass
  return out


def settle(world, body, steps=480):
  baked = tds_bake.bake(world)
  out = {}
  for backend in backends():
    batch = baked.batch(2, backend=backend, precision="float")
    for _ in range(steps):
      batch.step()
    state = batch.get("state")
    out[backend] = (state[0, baked.body(body).base_position],
                    bool(np.isfinite(state).all()))
  return out


class CapsuleContactsTest(unittest.TestCase):

  def test_parallel(self):
    w = tds_bake.World("test_capsules_parallel", dt=1 / 240, substeps=4,
                       iterations=30)
    w.add_ground(0.)
    w.add_capsule("a", RA, LA, mass=1., position=(0, 0, RA + 0.001),
                  orientation=ALONG_X)
    w.add_capsule("b", RB, 0.3, mass=0.5, position=(0, 0, 2 * RA + RB + 0.08),
                  orientation=ALONG_X)
    for backend, (p, finite) in settle(w, "b").items():
      self.assertTrue(finite, backend)
      self.assertAlmostEqual(p[2], 2 * RA + RB, delta=2e-3, msg=backend)
      self.assertLess(abs(p[1]), 5e-3, backend)

  def test_crossing_on_rollers(self):
    w = tds_bake.World("test_capsules_rollers", dt=1 / 240, substeps=4,
                       iterations=30)
    w.add_ground(0.)
    for name, y in (("a1", -0.12), ("a2", 0.12)):
      w.add_capsule(name, RA, LA, mass=1., position=(0, y, RA + 0.001),
                    orientation=ALONG_X)
    w.add_capsule("b", RB, 0.4, mass=0.5, position=(0.03, 0, 2 * RA + RB + 0.08),
                  orientation=ALONG_Y)
    for backend, (p, finite) in settle(w, "b").items():
      self.assertTrue(finite, backend)
      self.assertAlmostEqual(p[2], 2 * RA + RB, delta=2e-3, msg=backend)


if __name__ == "__main__":
  unittest.main()
