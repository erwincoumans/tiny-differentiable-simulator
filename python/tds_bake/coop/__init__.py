"""The cooperative engine of tds_bake: one warp (32 threads) per world, MuJoCo's dynamics and Newton solver.

Where the traced kernels of tds_bake run one thread per world through fully unrolled code (every candidate contact in a
dense contact problem), this engine runs a world on the 32 lanes of a warp with loops over the model's tables:
- bodies, dofs, contact candidates and constraint rows are spread over the lanes; a world's state is in shared memory;
- only touching contacts and violated limits become constraint rows (a warp ballot compacts them);
- the mass matrix, the Newton Hessian and their factors keep the sparsity of the kinematic tree (a contact row touches
  only the dofs of its body's chain, so M + J'DJ has the pattern of M and factors without fill);
- the constraint solver is MuJoCo's primal Newton method with soft constraints (solref / solimp), pyramidal friction
  cones and the implicitfast integrator, so the result follows MuJoCo.

    from tds_bake.coop import model, runtime
    cm = model.from_mujoco(mj_model)
    k = runtime.CoopKernel(cm)
"""
