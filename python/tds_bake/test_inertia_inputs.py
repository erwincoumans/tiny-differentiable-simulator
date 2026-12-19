"""Compare a batch of randomized inertias to independently baked URDFs."""
import tempfile
import unittest
from pathlib import Path

import numpy as np

from tds_bake import World, bake


FIELDS = [('trunk', 'mass_scale'), ('trunk', 'com_offset'),
          ('arm', 'com_offset'), ('arm', 'inertia_scale')]
NOMINAL = [1., 0., 0., 0., 0., 0., 0., 1.]
VARIANT = [1.4, .01, -.02, .03, .015, .01, -.02, .8]


def robot(p):
  def link(name, mass, com, moment):
    return f"""<link name="{name}">
      <inertial><origin xyz="{' '.join(map(str, com))}" rpy="0 0 0"/>
        <mass value="{mass}"/>
        <inertia ixx="{moment}" iyy="{moment}" izz="{moment}" ixy="0" ixz="0" iyz="0"/>
      </inertial>
      <collision><geometry><sphere radius="0.06"/></geometry></collision>
    </link>"""
  return f"""<robot name="pair">
    {link("trunk", 2*p[0], p[1:4], .12*p[0])}
    {link("arm", 1., [.1+p[4], *p[5:7]], .04*p[7])}
    <joint name="hinge" type="revolute">
      <parent link="trunk"/><child link="arm"/><origin xyz=".2 0 0" rpy="0 0 0"/>
      <axis xyz="0 1 0"/><limit lower="-2" upper="2" effort="10" velocity="10"/>
    </joint></robot>"""


class InertiaInputs(unittest.TestCase):
  backend = "serial"
  precision = "double"

  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.root = Path(tmp.name)

  def model(self, mode, fields, p):
    path = self.root / 'robot.urdf'
    path.write_text(robot(p))
    world = World('inertia_' + mode, solver='external' if mode == 'external' else 'tds',
                  ground=mode == 'contact', substeps=1, iterations=4)
    world.add_urdf('duck', str(path), position=(0, 0, .059), control='torque',
                   inertia_inputs=fields)
    return bake(world, backends=(), verbose=False)

  def compare(self, mode):
    def step(baked, n):
      batch = baked.batch(n, backend=self.backend, precision=self.precision)
      batch.set("control", [1.3])
      if n == 2:
        self.assertEqual(baked.body('duck').inertia_inputs['arm', 'com_offset'], slice(4, 7))
        np.testing.assert_array_equal(batch.get('params'), [NOMINAL, NOMINAL])
        for invalid in ([-1.] + NOMINAL[1:], [float('nan')] * 8, [1.]):
          with self.assertRaises(ValueError):
            batch.set('params', invalid)
        batch.set("params", VARIANT, worlds=[1])
      batch.step()
      arrays = [batch.get('state')]
      if mode == 'external':
        batch._batch.launch('articulation')
      if mode != 'step':
        arrays.append(batch.get('factor'))
      return np.concatenate(arrays, axis=1)

    baked = self.model(mode, FIELDS, NOMINAL)
    self.assertEqual(baked.split, mode == 'contact')
    actual = step(baked, 2)
    self.assertGreater(np.max(np.abs(actual[0]-actual[1])), 1e-5)
    for i, p in enumerate([NOMINAL, VARIANT]):
      ref = self.model(mode, None, p)
      self.assertEqual(ref.params_dim, 0)
      tol = 2e-5 if self.precision == 'float' else 1e-9
      np.testing.assert_allclose(actual[i], step(ref, 1)[0], rtol=tol, atol=tol)

  def test_contact(self):
    self.compare('contact')

  def test_step(self):
    self.compare('step')

  def test_external(self):
    self.compare('external')

  def test_invalid_inputs(self):
    for fields in ([('arm', 'x')], FIELDS * 2):
      with self.assertRaises(ValueError):
        self.model('step', fields, NOMINAL)
    with self.assertRaisesRegex(RuntimeError, 'unknown inertia link'):
      self.model('step', [('typo', 'com_offset')], NOMINAL)
    with self.assertRaisesRegex(ValueError, 'inertia_inputs'):
      World(solver='slots', ground=False).add_urdf('x', 'x.urdf', inertia_inputs=FIELDS)


if __name__ == '__main__':
  unittest.main()
