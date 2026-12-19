# tds_bake

Bake worlds of robots and objects into batched CUDA and CPU kernels, and
simulate thousands of copies at once. A world is described in Python or JSON,
traced with CppADCodeGen (src/bake), compiled with NVRTC for CUDA and with the
C++ compiler for the CPU, and kept in a cache (`~/.cache/tds_bake`, or
`TDS_BAKE_CACHE`), so that baking it again takes no time.

```bash
python -m tds_bake example g1_stand > g1.json     # a world to start from
python -m tds_bake schema                         # the JSON format
python -m tds_bake bake g1.json                   # ~20 s the first time
python -m tds_bake bench g1.json --num-worlds 4096
python -m tds_bake view g1.json --num-worlds 4096 --tiles-x 32 --tiles-y 24
python -m tds_bake view g1.json --num-worlds 4096 --mode scene --no-shadows
python -m tds_bake info g1.json                   # bodies, joints, contacts
python -m tds_bake list                           # the cache
```

```python
import tds_bake

world = tds_bake.World("g1_stand", dt=1 / 360, substeps=6, iterations=50)
world.add_urdf("g1", "unitree_g1/g1_29dof_with_hand_rev_1_0.urdf",
               position=(0, 0, 0.993), kp=1000, kd=10, armature=0.01,
               collision_links=["left_ankle_roll_link", "right_ankle_roll_link"])
baked = tds_bake.bake(world)            # or tds_bake.bake("g1.json")
batch = baked.batch(4096, backend="cuda", precision="float")
for frame in range(600):
  batch.step()                          # substeps time steps, on the GPU
g1 = baked.body("g1")
state = batch.get("state")              # numpy (4096, state_dim)
print(state[:, g1.base_position])
```

- `examples.py`: the example worlds (`g1_stand`, `g1_walk`, `g1_walk_body`,
  `g1_ball`, `piper_pick`: the AgileX Piper picking up a cube, moved by
  `python/examples/piper_pick.py`; `g1_external`, `laikago_external`,
  `piper_external`: robots whose contacts another engine solves, below).
- `world.py`: `World`, the JSON format (`SCHEMA_DOC`) and its checks.
- `baking.py`: generating, compiling (in parallel parts) and caching.
- `baked.py`, `batch.py`: a baked world, the layout of its arrays
  (`BodyLayout`) and batches of worlds, with numpy and zero-copy torch views.
- `render.py`: tiled or single 3D scene rendering with pytinyopengl3. With
  CUDA, the poses go to the OpenGL instance buffer on the GPU
  (CUDA-OpenGL interop, `TDS_BAKE_GL_INTEROP=0` copies them through the
  CPU).

Contacts: every pair of colliding geometries gives a fixed number of contact
points in every step (sphere-sphere, sphere-plane, capsule-plane, box-plane,
sphere-box, capsule-sphere; capsule-capsule: the closest points of the axes and
the other end of the first axis), and all of them are in the contact problem of every step, so
the cost grows with the number of candidate contacts. List only the colliding
links and contact spheres that a task needs, and restrict them with the
collision filters ("with"). CUDA needs NVRTC (the CUDA toolkit or
`pip install nvidia-cuda-nvrtc`), the CPU kernels a C++ compiler.

## Contacts solved by another engine

A world baked with `solver="external"` has no contacts of its own: its kernels
compute only the robots' dynamics, so that another engine can find and solve
the contacts of their links:

- `predict`: state, control -> velocity, the joint velocities after a time
  step without contacts (with the implicit PD of the control).
- `articulation`: state, control -> `factor`, the factorization
  M = L^T D L of each mass matrix (with the armature of the implicit PD), and
  `dof_axis`, the world motion vector of each degree of freedom, from which
  the engine builds the Jacobians of contacts on the links.
- `advance`: state, velocity -> next_state, the positions integrated with
  the joint velocities that the engine solved, and `links`, the link poses.

`BodyLayout` has the tree and the factor layout (`parent`, `factor_index`,
`factor_offset`, `link_dofs`), `Batch.stream` puts the kernels on the engine's
CUDA stream, and `urdf.UrdfInfo` has the links' collision and visual shapes.
`python -m tds_bake.test_external_kernels` checks the kernels.

## Randomizing inertial properties

For the `tds` and `external` solvers, request fields by URDF link name when
creating the robot. One bake can simulate different inertias in each world.
For example, if the base is named `trunk` and a child is named `head`,

```python
import numpy as np
import tds_bake

world = tds_bake.World()
world.add_urdf("robot", "robot.urdf", inertia_inputs=[
    ("trunk", "mass_scale"), ("trunk", "com_offset"), ("head", "com_offset")])
baked = tds_bake.bake(world)
batch = baked.batch(256)
fields = baked.body("robot").inertia_inputs
params = np.tile(baked.default_params(), (256, 1))
rng = np.random.default_rng(42)
params[:, fields["trunk", "mass_scale"]] = rng.uniform(.9, 1.1, (256, 1))
params[:, fields["head", "com_offset"]] = rng.uniform(-.002, .002, (256, 3))
batch.set("params", params)
batch.step()
```

`mass_scale` scales both mass and the inertia tensor at constant shape.
`inertia_scale` multiplies the tensor alone. Both must be positive and default
to one. `com_offset` adds XYZ in metres in the link frame, defaulting to zero.
The order of each body's fields determines its columns in `params`. Omit
`inertia_inputs` to keep the original kernel signatures. The slots solver
retains its separate `inertia_input` format for a single free rigid body.

Initialize the CppAD and CppADCodeGen submodules before creating a source
distribution with `python setup.py sdist`. Verify the installed generator
with `python -m unittest tds_bake.test_inertia_inputs`.
