"""Build the SO-101 leader asset sim/so101/so101.usda from model/so101.urdf (Isaac Sim URDF importer, fixed base).

  ~/IsaacSim_venv/bin/python sim/build_leader.py

The sim leader is a puppet: sim/run_sim.py writes its joint angles every frame. Collisions and gravity are off here, so
nothing (floor, its own links, the robot) pushes it off the commanded pose between frames.
"""
import shutil
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
URDF = HERE.parent / 'model' / 'so101.urdf'
OUT = HERE / 'so101'

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({'headless': True})
from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig  # noqa: E402
from pxr import PhysxSchema, Sdf, Usd, UsdPhysics  # noqa: E402

try:
    with tempfile.TemporaryDirectory() as tmp:
        entry = Path(URDFImporter(URDFImporterConfig(
            urdf_path=str(URDF), usd_path=tmp, merge_fixed_joints=True, fix_base=True, run_asset_transformer=True,
            joint_target_type='position', override_joint_stiffness=1000.0, override_joint_damping=10.0)).import_urdf())
        shutil.rmtree(OUT, ignore_errors=True)
        shutil.copytree(entry.parent, OUT, ignore=shutil.ignore_patterns('.asset-transformer*'))
        (OUT / entry.name).rename(OUT / 'so101.usda')
    # Collision shapes live in instance prototypes (payloads/instances.usda): edit that layer, not the composed stage
    inst = Sdf.Layer.FindOrOpen(str(OUT / 'payloads' / 'instances.usda'))
    n_col = 0
    def no_collision(path):
        global n_col
        spec = inst.GetPrimAtPath(path) if path.IsPrimPath() else None
        if spec is not None and 'PhysicsCollisionAPI' in str(spec.GetInfo('apiSchemas')):
            attr = Sdf.AttributeSpec(spec, 'physics:collisionEnabled', Sdf.ValueTypeNames.Bool)
            attr.default = False
            n_col += 1
    inst.Traverse('/', no_collision)
    inst.Save()
    st = Usd.Stage.Open(str(OUT / 'so101.usda'))
    root = st.GetDefaultPrim()
    vs = root.GetVariantSets()
    if 'Physics' in vs.GetNames():
        vs.GetVariantSet('Physics').SetVariantSelection('physx')
    n_body = 0
    for p in st.Traverse():
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxRigidBodyAPI.Apply(p).CreateDisableGravityAttr(True)
            n_body += 1
    print(f'collisions off: {n_col}, gravity off: {n_body} links', flush=True)
    st.GetRootLayer().documentation = 'SO-101 leader puppet, built by sim/build_leader.py'
    st.GetRootLayer().Save()
    print(f'built {OUT}/so101.usda, default prim {root.GetPath()}', flush=True)
except BaseException:
    import traceback
    traceback.print_exc()
    raise
finally:
    app.close()
