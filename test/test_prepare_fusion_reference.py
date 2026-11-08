"""Check geometry labels, missing surfaces and source-independent reference preparation."""

import json

import numpy as np
import pytest

from semantic_mapping.offline.prepare_fusion_reference import (
    SurfaceIndex, alignment_matrix, associate_endpoints, load_scene_surfaces, prepare,
    triangle_distances, voxel_reference,
)
from semantic_mapping.offline.static_geometry import closest_surface


def plane(z=0.):
    """Return a unit surface rather than a filled bounding box."""
    return np.array([[[0., 0., z], [1., 0., z], [0., 1., z]]])


def test_exact_distances_cover_projection_edges_and_degenerate_triangles():
    triangles = np.concatenate((plane(), np.array([[[0., 0., 0.]] * 3])))
    for point in ([.2, .2, .03], [2., 0., .5], [-1., -1., 0.]):
        actual = triangle_distances(np.asarray(point), triangles)
        for index in range(len(triangles)):
            assert actual[index] == pytest.approx(closest_surface(
                point, triangles[index:index + 1])[1])


def test_large_triangle_is_found_even_far_from_its_centroid():
    surface = SurfaceIndex(plane() * 100, [0])
    label, distance, reason = surface.match([.01, .01, .03], .05, .02)
    assert label == 0 and reason == 'known_surface'
    assert distance == pytest.approx(.03)
    assert surface.match([90., 90., 0.], .05, .02)[2] == 'off_surface'


def test_unknown_scene_object_and_class_boundaries_are_not_labeled_as_floor():
    surface = SurfaceIndex(np.concatenate((plane(), plane(.03))), [0, -1])
    assert surface.match([.2, .2, .01], .07, .02)[2] == 'class_boundary'
    assert surface.match([.2, .2, .03], .07, .02)[2] == 'unmapped_scene_object'
    indices = {'visual': SurfaceIndex(plane(), [0]),
               'collision': SurfaceIndex(plane(), [3])}
    labels, _, reasons = associate_endpoints([[.2, .2, .01]], indices)
    assert labels[0] == -1
    assert reasons == ['visual_collision_disagreement_or_distance']


def test_actual_sphere_primitive_competes_with_known_mesh_surfaces():
    surface = SurfaceIndex(plane(), [0], spheres=[(np.array([.2, .2, .31]), .31, -1)])
    assert surface.match([.2, .2, .01], .07, .02)[0] == -1
    spheres_only = SurfaceIndex(np.empty((0, 3, 3)), [],
                                spheres=[(np.zeros(3), .31, -1)])
    assert spheres_only.match([0, 0, .31], .05, .02)[2] == 'unmapped_scene_object'


def test_unresolved_or_mixed_returns_exclude_the_whole_voxel():
    points = np.array([[.01, .01, .01], [.02, .01, .01],
                       [.21, .01, .01], [.22, .01, .01], [.41, .01, .01]],
                      dtype=np.float32)
    reference = voxel_reference(points, np.array([3, -1, 3, 4, 0]),
                                np.array([.01, np.inf, .01, .01, .02]), .1)
    np.testing.assert_array_equal(reference['class_ids'], [-1, -1, 0])
    np.testing.assert_array_equal(reference['valid_mask'], [False, False, True])
    np.testing.assert_array_equal(reference['mixed_class_mask'], [False, True, False])
    np.testing.assert_array_equal(reference['unresolved_endpoint_count'], [1, 0, 0])


def poses():
    """Return a synchronized, identity world/odom alignment."""
    return {'alignment': {
        name: {'stamp': 1., 'frame': frame, 'position': [0., 0., 0.],
               'orientation': [0., 0., 0., 1.]}
        for name, frame in (('truth', 'world'), ('estimate', 'odom'))}}


def test_alignment_direction_and_time_checks():
    recording = poses()
    recording['alignment']['truth']['position'] = [1., 2., 3.]
    recording['alignment']['estimate']['position'] = [4., 5., 6.]
    np.testing.assert_allclose(alignment_matrix(recording)[:3, 3], [-3., -3., -3.])
    recording['alignment']['estimate']['stamp'] = 2.
    with pytest.raises(ValueError, match='synchronized'):
        alignment_matrix(recording)


def make_scene(tmp_path):
    """Build the subset of SDF/COLLADA used by the actual Small House scene."""
    asset = tmp_path / 'models' / 'floor'
    asset.mkdir(parents=True)
    (asset / 'plane.dae').write_text('''<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema">
      <asset><unit meter="1"/><up_axis>Z_UP</up_axis></asset>
      <library_geometries><geometry id="g"><mesh>
        <source id="p"><float_array>0 0 0 1 0 0 0 1 0</float_array>
          <technique_common><accessor stride="3"/></technique_common></source>
        <vertices id="v"><input semantic="POSITION" source="#p"/></vertices>
        <triangles><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2</p></triangles>
      </mesh></geometry></library_geometries>
      <library_visual_scenes><visual_scene id="s"><node><instance_geometry url="#g"/>
      </node></visual_scene></library_visual_scenes>
      <scene><instance_visual_scene url="#s"/></scene></COLLADA>''')
    (asset / 'model.sdf').write_text('''<sdf><model name="floor"><link name="link">
      <visual name="v"><geometry><mesh><uri>model://floor/plane.dae</uri></mesh>
      </geometry></visual>
      <collision name="c"><geometry><mesh><uri>model://floor/plane.dae</uri></mesh>
      </geometry></collision></link></model></sdf>''')
    worlds = tmp_path / 'worlds'
    worlds.mkdir()
    path = worlds / 'test.world'
    path.write_text('''<sdf><world name="world"><model name="FloorB_01_001">
      <include><uri>model://floor</uri></include><pose>0 0 0 0 0 0</pose>
      </model></world></sdf>''')
    return {'world_path': str(path), 'ontology_profile': 'indoor7', 'targets': []}


def test_scene_loader_honors_model_link_visual_pose_and_mesh_scale(tmp_path):
    case = make_scene(tmp_path)
    path = tmp_path / 'models/floor/model.sdf'
    original = path.read_text().replace(
        '<link name="link">', '<pose>2 0 0 0 0 0</pose><link name="link">'
        '<pose>0 3 0 0 0 0</pose>')
    original = original.replace('<geometry>', '<pose>1 0 0 0 0 0</pose><geometry>')
    original = original.replace('</uri>', '</uri><scale>2 2 1</scale>')
    path.write_text(original)
    indices, models = load_scene_surfaces(case, [0, 0, -1, 10, 10, 1], .05)
    points = indices['visual'].triangles.reshape(-1, 3)
    np.testing.assert_allclose(points.min(axis=0), [3., 3., 0.])
    np.testing.assert_allclose(points.max(axis=0), [5., 5., 0.])
    assert models[0]['class_id'] == 0


def test_reference_labels_do_not_depend_on_prediction_arrays(tmp_path, monkeypatch):
    monkeypatch.setenv('MPLCONFIGDIR', str(tmp_path / 'matplotlib'))
    case = make_scene(tmp_path / 'scene')
    run_directory = tmp_path / 'run'
    trace = run_directory / 'fusion_trace'
    trace.mkdir(parents=True)
    (run_directory / 'result.json').write_text(json.dumps({'case': case, 'recording': poses()}))
    (trace / 'parameters.json').write_text(json.dumps(
        {'ontology_profile': 'indoor7', 'voxel_size': .1}))
    (trace / 'events.jsonl').write_text(json.dumps(
        {'event': 'observation', 'file': 'frame.npz'}) + '\n')
    points = np.array([[.21, .21, .01], [.31, .21, .01], [.21, .31, .08]], dtype=np.float32)
    np.savez(trace / 'frame.npz', points=points, logits=np.zeros((3, 8)))
    first = tmp_path / 'first'
    result = prepare(run_directory, first, [-1, -1, -.1, 2, 2, 1])
    assert result['valid_candidate_voxels'] == 2
    assert result['excluded_voxels'] == 1
    np.savez(trace / 'frame.npz', points=points, logits=np.full((3, 8), np.nan))
    second = tmp_path / 'second'
    prepare(run_directory, second, [-1, -1, -.1, 2, 2, 1])
    with np.load(first / 'reference_labels.npz') as a:
        with np.load(second / 'reference_labels.npz') as b:
            np.testing.assert_array_equal(a['class_ids'], b['class_ids'])
            np.testing.assert_array_equal(a['voxel_keys'], b['voxel_keys'])
