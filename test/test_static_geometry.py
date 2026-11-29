"""Geometry references retain units, transforms and explicit metric meanings."""

from pathlib import Path

import numpy as np
import pytest

from semantic_mapping.offline.static_geometry import (
    closest_surface, load_dae_triangles, load_obj_triangles, load_target_references,
)


def test_collada_centimeters_and_scene_transform_are_both_applied(tmp_path):
    path = tmp_path / 'mesh.dae'
    path.write_text('''<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema">
      <asset><unit meter="0.01"/><up_axis>Z_UP</up_axis></asset>
      <library_geometries><geometry id="g"><mesh>
        <source id="p"><float_array>0 0 0 100 0 0 0 100 0</float_array>
          <technique_common><accessor stride="3"/></technique_common></source>
        <vertices id="v"><input semantic="POSITION" source="#p"/></vertices>
        <triangles><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2</p></triangles>
      </mesh></geometry></library_geometries>
      <library_visual_scenes><visual_scene id="s"><node>
        <translate>10 0 0</translate><scale>0.1 0.1 0.1</scale>
        <instance_geometry url="#g"/>
      </node></visual_scene></library_visual_scenes>
      <scene><instance_visual_scene url="#s"/></scene></COLLADA>''')
    triangles = load_dae_triangles(path)
    np.testing.assert_allclose(triangles, [[[.1, 0, 0], [.2, 0, 0], [.1, .1, 0]]])


def test_surface_distance_is_not_a_bbox_membership_label():
    triangles = np.array([[[0, 0, 0], [1, 0, 0], [0, 1, 0]]], dtype=float)
    point, distance = closest_surface([.2, .2, 1], triangles)
    np.testing.assert_allclose(point, [.2, .2, 0])
    assert distance == pytest.approx(1)
    point, _ = closest_surface([2, 0, 0], triangles)
    np.testing.assert_allclose(point, [1, 0, 0])


def test_collada_y_up_scene_rotation_already_places_mesh_z_up(tmp_path):
    path = tmp_path / 'y_up.dae'
    path.write_text('''<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema">
      <asset><unit meter="1"/><up_axis>Y_UP</up_axis></asset>
      <library_geometries><geometry id="g"><mesh>
        <source id="p"><float_array>0 0 0 1 0 0 0 0 1</float_array>
          <technique_common><accessor stride="3"/></technique_common></source>
        <vertices id="v"><input semantic="POSITION" source="#p"/></vertices>
        <triangles><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2</p></triangles>
      </mesh></geometry></library_geometries>
      <library_visual_scenes><visual_scene id="s"><node>
        <rotate>0 1 0 90</rotate><rotate>0 0 1 90</rotate>
        <instance_geometry url="#g"/>
      </node></visual_scene></library_visual_scenes>
      <scene><instance_visual_scene url="#s"/></scene></COLLADA>''')
    triangles = load_dae_triangles(path)
    np.testing.assert_allclose(triangles, [[[0, 0, 0], [0, 1, 0], [1, 0, 0]]], atol=1e-12)


def test_real_chair_mesh_has_meter_scale_bounds():
    asset = Path(__file__).resolve().parents[2] / (
        'unitree-go2-ros2/robots/configs/go2_config/worlds/aws_robomaker/small_house/models/'
        'aws_robomaker_residential_ChairA_01/meshes/aws_ChairA_01_visual.DAE')
    if not asset.exists():
        pytest.skip('Small House assets are an external simulation dependency')
    triangles = load_dae_triangles(asset)
    extent = np.ptp(triangles.reshape(-1, 3), axis=0)
    assert np.all((extent > .2) & (extent < 1.5))


def test_obj_quad_and_negative_indices_are_triangulated(tmp_path):
    path = tmp_path / 'quad.obj'
    path.write_text('v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1/1/1 2/2/1 3/3/1 -1/4/1\n')
    triangles = load_obj_triangles(path)
    assert triangles.shape == (2, 3, 3)
    np.testing.assert_allclose(triangles[0], [[0, 0, 0], [1, 0, 0], [1, 1, 0]])
    np.testing.assert_allclose(triangles[1], [[0, 0, 0], [1, 1, 0], [0, 1, 0]])


def test_load_target_references_resolves_fuel_models_and_obj(tmp_path):
    world = tmp_path / 'worlds' / 'hospital.world'
    world.parent.mkdir(parents=True)
    world.write_text('<sdf><world name="w"/></sdf>')
    mesh_dir = tmp_path / 'fuel_models' / 'AdjTable' / 'meshes'
    mesh_dir.mkdir(parents=True)
    (mesh_dir / 'AdjTable.obj').write_text('v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n')
    (tmp_path / 'fuel_models' / 'AdjTable' / 'model.sdf').write_text(
        '<sdf><model name="AdjTable"><link name="body"><visual name="v"><geometry><mesh>'
        '<uri>model://AdjTable/meshes/AdjTable.obj</uri>'
        '</mesh></geometry></visual></link></model></sdf>')
    refs = load_target_references({
        'world_path': str(world),
        'targets': [{'id': 'AdjTable_1', 'class': 'table', 'asset': 'model://AdjTable',
                     'gazebo_model': 'AdjTable_1', 'pose': [1., 2., 0., 0., 0., 0.]}],
    })
    assert 'AdjTable_1' in refs
    np.testing.assert_allclose(refs['AdjTable_1'].triangles[0, 0], [1., 2., 0.])
