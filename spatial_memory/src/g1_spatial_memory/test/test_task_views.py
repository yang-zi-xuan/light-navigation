"""Full input, projection, immutable views, official meshes and bounded caching."""
import base64
import copy
import io
import json
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE/'scripts'))
from task_views import TaskViews, _OfficialBody, _triangles, _camera, _draw_depth_key, _font
from body_kinematics import G1Model


def snapshot(count):
    return dict(frame='map', session='123', revision='7', pose_ns='1000000000', fresh=True,
                base=dict(position=[0, 0, 0], orientation=[0, 0, 0, 1]), sole_z_m=-.8,
                cloud_complete=True, cloud_point_count=count)


def args(**extra):
    return dict(view='base_forward', width=65, height=65, point_radius=0, anchors=False, **extra)


class TaskViewTests(unittest.TestCase):
    def test_index_model_sites_match_official_distal_mesh_edges(self):
        directory = os.environ.get('G1_TASK_MODEL_DIR') or PACKAGE.parent/'g1_console/web/public/g1-model'
        assets = _OfficialBody(directory)
        config = json.loads((PACKAGE/'config/g1_dfq_fingers.json').read_text())
        self.assertEqual(config['source_sha256'], assets.manifest['source']['urdf_sha256'])
        for link, sign in [('L_index_intermediate', -1), ('R_index_intermediate', 1)]:
            visual, = assets.manifest['links'][link]
            vertices, _, _ = assets.mesh(visual['mesh'])
            # The source mesh is expressed directly in link coordinates.
            self.assertEqual((visual['xyz'], visual['quat_xyzw'], visual['scale']),
                             ([0,0,0], [0,0,0,1], [1,1,1]))
            distal = sign * vertices[:, 1]
            edge = vertices[distal == distal.max()]
            np.testing.assert_allclose(config['model_tip_m'][link], (edge.min(axis=0) + edge.max(axis=0)) / 2,
                                       rtol=0, atol=1e-8)

    def test_default_color_tracks_optical_depth_without_changing_pixel_hits(self):
        points = np.array([[.5,.12,0], [2.,-.48,0]], np.float32)
        renderer = TaskViews()
        def render(**options):
            meta, images = renderer.render(args(**options),snapshot(2),[points])
            rgb = np.asarray(Image.open(io.BytesIO(base64.b64decode(images[0]['data']))))
            return meta, rgb
        meta, depth_rgb = render(depth_range_m=[.5,2.])
        old, height_rgb = render(color_by='height')
        self.assertEqual(meta['depth_scale_m'],[.5,2.])
        indices = np.argwhere(np.any(height_rgb != [23,43,54], axis=2))
        self.assertEqual(len(indices), 2)
        hits = []
        for v,u in indices:
            pixel = [[int(u),int(v)]]
            hit = renderer.sample(meta['view_ref'],pixel)['samples'][0]
            self.assertEqual(hit,renderer.sample(old['view_ref'],pixel)['samples'][0])
            hits.append((hit['depth_m'],depth_rgb[v,u].tolist(),height_rgb[v,u].tolist()))
        near,far = sorted(hits)
        self.assertEqual(near[1],[255,231,100])
        self.assertEqual(far[1],[37,135,198])
        self.assertEqual(near[2],far[2])
        with self.assertRaises(ValueError):
            render(depth_range_m=[2.,1.])

    def test_main_depth_key_occupies_only_empty_pixels_and_preserves_depth_image(self):
        points = np.array([[.5,.12,0], [2.,-.48,0]], np.float32)
        renderer = TaskViews()
        options = dict(view='base_forward', width=400, height=180, depth_range_m=[.5,2.],
                       depth_encoding='millimetres_u16')
        marks = [dict(name='panel', position_m=points[0].tolist())]
        with patch('task_views._draw_depth_key', return_value=None):
            old, plain = renderer.render(options, snapshot(2), [points], marks)
        result, with_key = renderer.render(options, snapshot(2), [points], marks)
        self.assertEqual(plain[1], with_key[1])
        def pixels(block):
            return np.asarray(Image.open(io.BytesIO(base64.b64decode(block['data']))))
        original, rgb = pixels(plain[0]), pixels(with_key[0])
        x0,y0,x1,y1 = result['color_key']['legend_box']
        self.assertTrue(np.all(original[y0:y1+1,x0:x1+1] == [23,43,54]))
        changed = np.any(rgb != original, axis=-1)
        self.assertGreater(changed.sum(), 100)
        changed[y0:y1+1,x0:x1+1] = False
        self.assertFalse(changed.any())
        self.assertEqual(rgb[y1-4, x0+4].tolist(), [255,231,100])
        self.assertEqual(rgb[y1-4, x1-4].tolist(), [37,135,198])
        selected = renderer.region(result['view_ref'], [x0,y0,x1,y1])['region']
        self.assertEqual(selected['unknown_pixels'], (x1-x0+1)*(y1-y0+1))
        self.assertEqual(result['marks'], old['marks'])

    def test_depth_key_skips_corners_with_hits_dilation_or_overlays(self):
        width, height = 400, 180
        background = (23,43,54)
        image = Image.new('RGB', (width, height), background)
        hits = np.zeros((height, width), dtype=np.uint8)
        # Raw hit even if its displayed color matches the background.
        hits[-12,12] = 2
        # Display-only contents (dilated points, anchors or drawn mark labels).
        image.putpixel((width-12, height-12), (255,143,56))
        image.putpixel((12, 12), (19,35,43))
        image.putpixel((width-12, 12), (255,255,255))
        before = image.tobytes()
        self.assertIsNone(_draw_depth_key(image, hits, (0.4,0.7), _font()))
        self.assertEqual(before, image.tobytes())
        image.putpixel((width-12, 12), background)
        x0, y0, x1, y1 = _draw_depth_key(image, hits, (0.4,0.7), _font())
        self.assertTrue(x0 > width//2 and y1 < height//2)

    def test_metric_png_and_rectangle_match_the_same_hits(self):
        renderer = TaskViews()
        points = np.array([[1.2564,0,0],[2,.2,.1]],np.float32)
        meta, images = renderer.render(args(depth_encoding='millimetres_u16'),snapshot(2),[points])
        array = np.asarray(Image.open(io.BytesIO(base64.b64decode(images[1]['data']))))
        self.assertEqual(int(array[32,32]),1256)
        self.assertEqual(int(array[0,0]),0)
        lookup = renderer.region(meta['view_ref'],[0,0,64,64])
        self.assertEqual(lookup['region']['environment_pixels'],2)
        self.assertEqual(lookup['region']['unknown_pixels'],65*65-2)
        for hit in lookup['samples']:
            u,v = hit['pixel']
            self.assertLessEqual(abs(int(array[v,u])/1000-hit['depth_m']),.0005)

    def test_all_points_and_z_buffer_across_chunks(self):
        # A unique near point is beyond the old 8192 limit and after a full 65536 block.
        distant = np.tile([4., 0., 0.], (100003, 1)).astype(np.float32)
        data = [distant[:65536], distant[65536:], np.array([[1.25, 0., 0.]], np.float32)]
        renderer = TaskViews()
        meta, images = renderer.render(args(depth=True), snapshot(100004), iter(data), [])
        self.assertEqual(meta['submitted_points'], 100004)
        self.assertEqual(meta['source_points'], 100004)
        self.assertEqual(meta['projected_points'], 100004)
        self.assertEqual(meta['valid_pixels'], 1)
        self.assertEqual(len(images), 2)
        for block in images:
            self.assertEqual(Image.open(io.BytesIO(base64.b64decode(block['data']))).size, (65, 65))
        hit = renderer.sample(meta['view_ref'], [[32, 32]])['samples'][0]
        self.assertEqual(hit['position_m'], [1.25, 0, 0])
        self.assertEqual(hit['depth_m'], 1.25)

    def test_projection_and_world_coordinate_are_consistent(self):
        scene = snapshot(1)
        scene['base'] = dict(position=[2, 3, 1], orientation=[0, 0, np.sqrt(.5), np.sqrt(.5)])
        # Camera forward is map +Y; camera right is map +X; camera up map +Z.
        point = np.array([[2.4, 5., 1.2]], np.float32)
        renderer = TaskViews()
        meta, _ = renderer.render(args(), scene, [point], [])
        m = np.asarray(meta['camera']['map_from_camera'])
        local = (point[0]-m[:3, 3]) @ m[:3, :3]
        u = int(np.floor(32+32.5*local[0]/local[2]+.5))
        v = int(np.floor(32+32.5*local[1]/local[2]+.5))
        hit = renderer.sample(meta['view_ref'], [[u, v]])['samples'][0]
        np.testing.assert_allclose(hit['position_m'], point[0])
        self.assertAlmostEqual(hit['depth_m'], 2)

    def test_dilation_marks_and_depth_labels_do_not_create_measurements(self):
        renderer = TaskViews()
        options = args(depth=True)
        options['point_radius'] = 2
        meta, _ = renderer.render(options, snapshot(1), [np.array([[2., 0, 0]])],
                                  [dict(name='contact', position_m=[2., 0, 0])])
        hits = renderer.sample(meta['view_ref'], [[32, 32], [33, 32], [8, 8]])['samples']
        self.assertEqual([v['status'] for v in hits], ['ok', 'unknown', 'unknown'])
        self.assertEqual(meta['marks'][0]['view_pixel'], [32, 32])

    def test_old_view_retains_its_geometry_and_expiry_never_reprojects(self):
        now = [0.]
        renderer = TaskViews(ttl_s=2., clock=lambda: now[0])
        point = np.array([[2., 0, 0]], np.float32)
        old, _ = renderer.render(args(), snapshot(1), [point], [])
        point[0, 0] = 4
        scene = snapshot(1)
        scene['revision'] = '8'
        new, _ = renderer.render(args(), scene, [point], [])
        self.assertEqual(renderer.sample(old['view_ref'], [[32, 32]])['samples'][0]['position_m'][0], 2)
        self.assertEqual(renderer.sample(new['view_ref'], [[32, 32]])['samples'][0]['position_m'][0], 4)
        now[0] = 3
        expired = renderer.sample(old['view_ref'], [[32, 32]])
        self.assertEqual(expired['status'], 'view_expired')
        self.assertEqual(expired['samples'], [])

    def test_incomplete_cloud_cannot_be_published_as_full_view(self):
        renderer = TaskViews()
        scene = snapshot(1)
        scene.pop('cloud_complete')
        meta, images = renderer.render(args(), scene, [], [])
        self.assertEqual(meta['status'], 'loading')
        self.assertFalse(images)
        meta, images = renderer.render(args(), snapshot(2), [np.array([[1., 0, 0]])], [])
        self.assertEqual(meta['reason'], 'incomplete_chunk_stream')
        self.assertNotIn('view_ref', meta)
        with self.assertRaises(ValueError):
            renderer.render(args(), snapshot(0), [np.array([[1., 0, 0]])], [])

    def test_roi_clips_explicitly_without_sampling(self):
        renderer = TaskViews()
        data = np.array([[1., 0, 0], [2., 0, 0], [3., 0, 0]])
        meta, _ = renderer.render(args(roi=dict(center=[2, 0, 0], half_extent=[.2, .2, .2])), snapshot(3), [data], [])
        self.assertEqual(meta['source_points'], 3)
        self.assertEqual(meta['submitted_points'], 1)
        self.assertEqual(renderer.sample(meta['view_ref'], [[32, 32]])['samples'][0]['position_m'][0], 2)

    def test_top_projection_and_chest_requires_torso(self):
        renderer = TaskViews()
        meta, _ = renderer.render(dict(view='top', width=65, height=65, span_m=8., body=False), snapshot(1), [np.array([[0., 0, 0]])], [])
        self.assertTrue(meta['camera']['orthographic'])
        self.assertEqual(renderer.sample(meta['view_ref'], [[32, 32]])['samples'][0]['depth_m'], 6)
        with self.assertRaisesRegex(ValueError, 'torso'):
            renderer.render(dict(view='chest'), snapshot(1), [np.array([[1., 0, 0]])], [])

    def test_pixel_cache_budget_evicts_whole_views(self):
        renderer = TaskViews(cache_bytes=100000)
        a, _ = renderer.render(args(), snapshot(1), [np.array([[1., 0, 0]])], [])
        b, _ = renderer.render(args(), snapshot(1), [np.array([[2., 0, 0]])], [])
        self.assertEqual(renderer.sample(a['view_ref'], [[32, 32]])['status'], 'view_expired')
        self.assertEqual(renderer.sample(b['view_ref'], [[32, 32]])['status'], 'ok')
        self.assertLessEqual(renderer.bytes, 100000)

    def test_invalid_geometry_and_limits(self):
        renderer = TaskViews()
        for options in [args(), dict(view='look_at', origin_m=[0, 0, 0], look_at=[0, 0, 0]), dict(width=4096)]:
            with self.assertRaises(ValueError):
                renderer.render(options, snapshot(1), [np.array([[1, 0, 0]], np.int64)], [])
        with self.assertRaises(ValueError):
            renderer.render(args(), snapshot(1), [np.array([1., 0, 0])], [])
        meta, _ = renderer.render(args(), snapshot(1), [np.array([[np.nan, 0, 0]])], [])
        self.assertEqual(meta['finite_points'], 0)
        with self.assertRaises(ValueError):
            renderer.sample(meta['view_ref'], [[-1, 32]])

    def test_perspective_triangle_occlusion_matches_ray(self):
        camera = _camera(args(), snapshot(0))
        depth = np.full(65*65, np.inf, np.float32)
        xyz = np.full((65*65, 3), np.nan, np.float32)
        kind = np.zeros(65*65, np.uint8)
        colors = np.zeros((65*65, 3), np.uint8)
        # Slanted triangle, with a central ray intersection on x = 2+y.
        vertices = np.array([[1., -1., -1.], [3., 1., -1.], [2., 0., 1.]])
        _triangles(vertices, np.array([[0, 1, 2]]), [100, 100, 100], camera, depth, xyz, kind, colors)
        index = 32*65+32
        self.assertEqual(kind[index], 2)
        np.testing.assert_allclose(xyz[index], [2, 0, 0], atol=1e-6)
        self.assertAlmostEqual(depth[index], 2)

    def test_near_crossing_triangle_is_clipped_without_hole(self):
        camera = _camera(args(), snapshot(0))
        depth = np.full(65*65, np.inf, np.float32)
        xyz = np.full((65*65, 3), np.nan, np.float32)
        kind = np.zeros(65*65, np.uint8)
        colors = np.zeros((65*65, 3), np.uint8)
        vertices = np.array([[-.1, -.2, -.2], [.2, .2, -.2], [.2, 0., .2]])
        crossing = _triangles(vertices, np.array([[0, 1, 2]]), [100, 100, 100], camera, depth, xyz, kind, colors)
        self.assertEqual(crossing, 0)
        self.assertGreater(np.count_nonzero(kind), 100)
        self.assertTrue(np.all(depth[kind == 2] >= camera['near']-1e-6))
        self.assertEqual(kind[32*65+32], 2)

    def test_official_meshes_and_synchronised_joint_pose(self):
        model = G1Model(PACKAGE/'config/g1_body_29dof.json')
        body = model.geometry(np.zeros(29), np.eye(4))
        body.update(status='ok', fresh=True, overlay_allowed=True, frame='map', session='123', pose_ns='1000000000')
        scene = snapshot(0)
        scene['body'] = body
        renderer = TaskViews(model_dir=os.environ.get('G1_TASK_MODEL_DIR'))
        meta, _ = renderer.render(dict(view='overview', width=160, height=128), scene, [], [])
        self.assertEqual(meta['body']['status'], 'official_urdf_visual')
        record = renderer.cache[meta['view_ref']]
        self.assertGreater(np.count_nonzero(record['kind'] == 2), 20)
        body_pixel = np.flatnonzero(record['kind'] == 2)[0]
        hit = renderer.sample(meta['view_ref'], [[int(body_pixel % 160), int(body_pixel//160)]])['samples'][0]
        self.assertEqual(hit['status'], 'body')
        self.assertFalse(hit['selectable'])
        hidden, _ = renderer.render(dict(view='overview', width=160, height=128, environment_only=True), scene, [], [])
        self.assertEqual(hidden['valid_pixels'], 0)
        self.assertEqual(hidden['body']['status'], 'environment_only')
        stale = copy.deepcopy(scene)
        stale['body']['pose_ns'] = '500000000'
        meta, _ = renderer.render(dict(view='overview', width=160, height=128), stale, [], [])
        self.assertFalse(meta['body']['occlusion_available'])

    def test_legacy_front_anchors_reference_actual_full_cloud(self):
        renderer = TaskViews()
        yy, zz = np.meshgrid(np.linspace(-1.5, 1.5, 40), np.linspace(-1, 1, 30))
        points = np.column_stack((np.full(yy.size, 2.), yy.ravel(), zz.ravel()))
        options = args()
        options['anchors'] = True
        meta, _ = renderer.render(options, snapshot(len(points)), [points], [])
        self.assertGreater(len(meta['anchors']), 0)
        for anchor in meta['anchors']:
            value = renderer.sample(meta['view_ref'], [anchor['view_pixel']])['samples'][0]
            np.testing.assert_allclose(value['position_m'], anchor['map_xyz'])


if __name__ == '__main__':
    unittest.main()
