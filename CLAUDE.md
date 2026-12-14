# CLAUDE.md

## What this is

DefGraspSim (Huang, Narang, Eppner, Sundaralingam, Macklin, Bohg, Hermans, Fox, "DefGraspSim: Physics-Based
Simulation of Grasp Outcomes for 3D Deformable Objects", RA-L 2022): a framework that evaluates Franka Panda
grasps on 3D deformable (FEM, tetrahedral) objects in NVIDIA Isaac Gym (Preview, FleX FEM backend). Four
grasp tests: **pickup**, **reorient** (rotate about one of 16 directions), **shake** (linear acceleration with
constant jerk until contact loss) and **twist** (angular acceleration). Results (stresses, strain energy,
deformation, contact features, success / failure accelerations) are written to per-grasp h5 files.

## Layout

- `run_grasp_evaluation.py` - CLI (`--object --grasp_ind --youngs --density --poissons --friction --mode
  --ori_start --ori_end --tag`), builds a `GraspEvaluator`.
- `grasp_evaluator/grasp_evaluator.py` - Isaac Gym scene setup (platform, soft body from `.tet`, Panda hand
  URDF `franka_description/robots/franka_panda_fem_simple_v4_with_arm.urdf`), parallel envs (one per direction),
  main loop, h5 writing.
- `utils/pandafsm.py` - per-env state machine for the grasp tests (close, squeeze to target force, lower
  platform, reorient / shake / twist); `utils/panda_fk.py` - twist-based FK / Jacobian of the 6-DOF floating
  hand + fingers; `utils/tet_based_metrics.py` - von Mises stress, strain energy per tet; `utils/metrics_features_utils.py`
  - deformation metrics (rigid-motion removal), Panda RPY from grasp quaternion, h5 writer;
  `utils/uniform_sphere.py` - the 16 directions.
- `mesh_to_tet.py` - fTetWild `.mesh` -> Isaac Gym `.tet`; `make_master_h5s.py` - merges per-grasp results;
  `tet_viz.py` - plotly viewer.
- `graspsampling-py-defgraspsim/` - NVIDIA grasp sampling library (grid/uniform/polar/approach/antipodal samplers,
  Panda hand model, collision checks) used to make `<object>_grasps.h5` (`poses`, N x 7, `[px py pz w x y z]`).
- `examples/example.md` - full walkthrough on the `rectangle` object. `tests/utils/` - pytest unit tests
  (`*_test.py`).
- All binary assets (meshes, `.tet`, grasp h5, images, Panda meshes) are **symlinks into `drive_files/`**, which
  `get_drive_files.sh` used to download from Google Drive. Both Drive file IDs now return a sign-in page
  (HTTP 401), so these links are dangling.

## Build / run (upstream)

```bash
# Isaac Gym Preview (NVIDIA developer login required): cd isaacgym/python && pip install -e .
./get_drive_files.sh        # Drive zip -> drive_files/ (no longer public)
pip install -e .
run_grasp_evaluation --object=rectangle --grasp_ind=3 --youngs=2e5 --density=1000 \
    --ori_start=10 --ori_end=10 --mode=reorient --write
```

## Docker (replication)

Isaac Gym cannot be downloaded without an NVIDIA account, so the simulator is not in the image. `Dockerfile`
(Ubuntu 22.04, Python 3.10, numpy 1.21 / trimesh 3.9, fTetWild built from source at a pinned commit with `-j3`)
runs the Isaac-Gym-free part of the workflow:

- `docker/demo/run_demo.sh` (default CMD): `pytest tests/utils/panda_fk_test.py`, then `docker/demo/run_demo.py`.
- `docker/demo/run_demo.py`: rectangular prism 10 x 4 x 3 cm -> STL -> `FloatTetwild_bin` -> `mesh_to_tet.py` ->
  `.tet` (checks total tet volume = box volume); `AntipodalSampler` with the Panda gripper (collision meshes
  `hand.stl`/`finger.stl` downloaded from `franka_ros` 0.8.0 into `/opt/panda_gripper`) -> collision /
  closing-region filter -> `rectangle_grasps.h5`; repository metric code checked against analytic values
  (zero deformation under rigid motion, 10% squeeze, uniaxial strain energy V s^2 / 2E, `get_franka_rpy`).
  Env: `DEMO_OUT`, `DEMO_GRASPS`, `DEMO_SEED`. Prints `[demo] RESULT: PASS|FAIL`.
- `docker/stubs/isaacgym/gymapi.py`: pure-Python `Vec3`/`Quat`/`Transform` only, so that the math utilities and
  their unit tests import; it is not a simulator.

```bash
docker build --progress=plain -t osrr/nvlabs__defgraspsim:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/nvlabs__defgraspsim:demo
```

Known upstream issues: `tests/utils/metrics_features_utils_test.py` tests `get_desired_rpy`, which no longer
exists in `utils/metrics_features_utils.py`; `graspsampling` uses `np.bool` (needs numpy < 1.24).
