"""Write the benchmark scene (converted cell + N settled pipes) as one MJCF file,
so that tools outside this environment (MuJoCo Warp) can load the same model.

    .envs/mujoco/bin/python mujoco/export_bench_scene.py --n 10
Writes local_assets/<robot>/bench_N<n>.xml and a settled start state (.npy).
"""
import argparse, os, sys
import mujoco
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import wisepack_mj as W
from bench_cpu import extra_pipes

ap = argparse.ArgumentParser(); ap.add_argument("--robot", default="panda"); ap.add_argument("--n", type=int, default=10)
ap.add_argument("--substeps", type=int, default=8)
a = ap.parse_args()
cell = W.Cell(a.robot, substeps=a.substeps, extra_items=extra_pipes(a.n))
ad = W.MjAdapter(cell); ad.command_home()
for _ in range(360):
    cell.step_frame()
out = os.path.join(W.EXP, "local_assets", a.robot, f"bench_N{a.n}.xml")
open(out, "w").write(cell.spec.to_xml())
np.save(out[:-4] + "_state.npy", {"qpos": cell.d.qpos.copy(), "ctrl": cell.d.ctrl.copy(), "dof_damping": cell.m.dof_damping.copy(),
                                  "ncon": int(cell.d.ncon), "nefc": int(cell.d.nefc)}, allow_pickle=True)
print(f"wrote {out}: nq {cell.m.nq}, nv {cell.m.nv}, ngeom {cell.m.ngeom}, settled contacts {cell.d.ncon}, constraint rows {cell.d.nefc}")
