"""Only synthetic or local models, no SDK connection."""
import json
import numpy as np
import pytest
import mujoco as mj

trimesh = pytest.importorskip("trimesh")
pytest.importorskip("scipy")
from tools import produce
from tools.real import orange_roll as roll


def test_batches_are_append_only(tmp_path, monkeypatch):
    monkeypatch.setattr(produce,'PROJECT',tmp_path)
    monkeypatch.setattr(produce,'ROOT',tmp_path/'library')
    monkeypatch.setattr(produce,'CATALOG',tmp_path/'catalog')
    p=tmp_path/'mandarin.glb'
    original=trimesh.creation.icosphere(radius=.032).export(file_type='glb')
    p.write_bytes(original)
    produce.add(p,'sample',1,'橘子')
    produce.add(p,'sample',1,'橘子')
    saved=json.loads((produce.CATALOG/'mandarin-sample-001.json').read_text())
    p.write_bytes(trimesh.creation.icosphere(radius=.04).export(file_type='glb'))
    with pytest.raises(FileExistsError):
        produce.add(p,'sample',1,'橘子')
    produce.add(p,'sample',2,'橘子')
    assert (tmp_path/saved['file']).read_bytes()==original
    assert produce.sample('mandarin-sample-002').extents[0]>.075
    (tmp_path/saved['file']).write_bytes(b'bad sample')
    with pytest.raises(ValueError,match='identity'):
        produce.sample('mandarin-sample-001')


def test_free_fruit_and_unloaded_hand():
    if not (produce.ROOT/'feishu_20261231/mandarin/001/mandarin.glb').exists():
        pytest.skip('requires produce asset snapshot')
    m=roll.bench(produce.DEFAULT,.19,.5,.0005,-10.)
    assert m.jnt_type[-1]==mj.mjtJoint.mjJNT_FREE
    assert m.body('mandarin').mass[0]==pytest.approx(.19)
    assert m.geom('board').id==0 and m.geom('fruit').id==27
    assert m.body(m.geom_bodyid[1]).name=='r_wrist'
    d=mj.MjData(m)
    d.qpos[1]=.003
    d.ctrl[:]=d.qpos[2:22]=roll.b.Q+roll.b.preset_delta()
    for _ in range(500):
        d.qpos[:2]=[0,.003]
        d.qvel[:2]=0.
        mj.mj_step(m,d)
    assert np.max(abs(d.qpos[2:22]-d.ctrl))<1e-6
    assert d.qpos[24]<.0003
    assert d.ncon>0
