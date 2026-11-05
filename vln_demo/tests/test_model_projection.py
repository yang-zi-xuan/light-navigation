"""Model-only receipt compaction, without ROS, SDK, API or live hardware."""
import copy
import json
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from agent_harness.model_projection import compact_tool_outputs, compact_memory_overview, compact_navigation_state


def project(tool, value, arguments=None):
    call = {"type":"function_call", "call_id":"call1", "name":tool,
            "arguments":json.dumps(arguments or {})}
    output = {"type":"function_call_output", "call_id":"call1",
              "output":[{"type":"input_text", "text":json.dumps(value)}]}
    items = [call, output]
    result = compact_tool_outputs(items)
    return json.loads(result[1]["output"][0]["text"]), items, result


class ProjectionTests(unittest.TestCase):
    def test_fused_view_keeps_layer_ages_and_does_not_imply_synchronization(self):
        geometry = {'xmin': 10.05, 'xmax': 159.95, 'ymin': -4.95, 'ymax': 144.95,
                    'plot_rect': [0, 0, 1499, 1499], 'pixels_per_metre': 10,
                    'source_topics': ['/esdf_map', '/dynamic_obstacles']}
        layers = {'source_topics': ['/esdf_map', '/dynamic_obstacles'],
                  'source_stamps_ns': {'/esdf_map': 100, '/dynamic_obstacles': 200},
                  'source_ages_s': {'/esdf_map': 30.0, '/dynamic_obstacles': 0.1},
                  'source_skew_s': 29.9, 'synchronized': False,
                  'esdf_snapshot_reused': True,
                  'freshness_basis': 'live navigation and obstacles; reusable session ESDF',
                  'layer_legend': {'esdf': 'distance field', 'obstacles': '#e65100'}}
        payload = {'ok': True, 'fresh': True, 'view': 'fused',
                   'views': {'grid': {'legacy': True}, 'fused': geometry}, **layers}
        result, _, _ = project('observe_lidar', payload)
        self.assertEqual(result['views'], {'fused': geometry})
        for key, expected in layers.items():
            self.assertEqual(result[key], expected)

    def test_lidar_selected_view_retains_coordinate_and_health_contract(self):
        view = {"xmin":-4.5,"xmax":6.0,"ymin":-3.0,"ymax":5.0,
                "pixels_per_metre":31.2,"plot_rect":[60,65,920,605],
                "x_right":True,"y_up":True,"width":960,"height":720,
                "source_grid_width":115,"source_grid_height":115,
                "source_grid_origin_x":-3.0,"source_grid_bounds":{"xmin":-3},
                "source_grid_stamp_ns":123,"source_kind":"accumulated_atlas",
                "source_grid_available":True,"new_external_warning":"not calibrated"}
        payload = {"ok":True,"view":"local","views":{"overview":view,"local":view},
                   "pose":{"x":1.1,"y":2.7,"yaw":2.4},"frame_id":"map","units":"m",
                   "pose_stamp_ns":124,"observation_stamp_ns":123,"stamp_ns":123,
                   "health":{"map":False,"lio":True},"fresh":False,"ready":False,
                   "map_session_id":"internal","control_epoch":44,"generation":5,
                   "owner_id":"task1","snapshot_id":"internal:1","trajectory_samples":1000,
                   "new_sensor_field":{"ok":False,"message":"keep this"}}
        result, original, projected = project('observe_lidar', payload, {"view":"overview"})
        self.assertEqual(set(result['views']), {'local'})
        self.assertEqual(result['views']['local']['plot_rect'], [60,65,920,605])
        self.assertEqual(result['views']['local']['pixels_per_metre'], 31.2)
        self.assertEqual(result['views']['local']['source_grid_stamp_ns'], 123)
        self.assertEqual(result['views']['local']['new_external_warning'], 'not calibrated')
        self.assertNotIn('source_grid_width',result['views']['local'])
        self.assertNotIn('owner_id',result)
        self.assertNotIn('trajectory_samples',result)
        self.assertEqual(result['health'],payload['health'])
        self.assertIs(result['ready'],False)
        self.assertEqual(result['new_sensor_field'],payload['new_sensor_field'])
        self.assertEqual(projected[0],original[0])
        self.assertEqual(json.loads(original[1]['output'][0]['text']),payload)

    def test_lidar_goal_status_endpoint_and_unknown_outcome_are_preserved(self):
        goal = {'goal_id':'g1','control_epoch':44,'owner_id':'task1','status':'failed',
                'reason':'blocked','x':-4,'y':8,'has_yaw':True,'yaw':2.35,
                'endpoint_x':-3.9,'progress':.6,'new_field':'retain'}
        result, _, _ = project('observe_lidar',{'ok':False,'active_goal':goal,
            'error':'navigation_service_timeout','command_outcome_unknown':True,
            'may_have_applied':True,'health':{'map':False}})
        self.assertNotIn('goal_id',result['active_goal'])
        for key in ('status','reason','x','y','has_yaw','yaw','endpoint_x','progress','new_field'):
            self.assertEqual(result['active_goal'][key],goal[key])
        self.assertTrue(result['command_outcome_unknown'])
        self.assertTrue(result['may_have_applied'])
        self.assertEqual(result['error'],'navigation_service_timeout')

    def test_unknown_view_layout_is_not_guessed(self):
        payload = {'ok':True,'view':'future','views':{'other':{'transform':'special'}}}
        result, _, _ = project('observe_lidar',payload)
        self.assertEqual(result,payload)

    def test_successful_pocket_keeps_readback_and_post_aim_image_evidence(self):
        position = {'pan_deg':.2,'tilt_deg':0,'roll_deg':0,'zoom_ratio':1,
                    'angle_reference':'device_uncalibrated'}
        state = {'ok':True,'fresh':True,'connected':True,'position':position,
                 'stamp_ns':210,'receive_time_ns':310,'age_ms':1,'source_age_ms':2}
        frame = {'ok':True,'fresh':True,'stamp_ns':220,'receive_time_ns':320,
                 'post_aim_frame':True,'width':640,'height':360,'jpeg_width':640,'jpeg_height':360,
                 'upstream_ok':True,'new_external_flag':'keep'}
        payload = {'ok':True,'stage':'complete','failure_stage':None,'requested_position':{'pan_deg':0,'tilt_deg':0},
            'reported_position':position,'confirmation':'state_readback','physical_arrival_confirmed':False,
            'state_confirmed_at_unix_ns':200,'issued_at_unix_ns':100,
            'state_confirmed_monotonic_ns':300,'state_before':state,'state_after':state,
            'control_results':[{'ok':True,'success':True,'outcome':'accepted','control':'tilt_deg','requested_value':0}],
            'axis_confirmations':{'tilt_deg':{'confirmation':'state_readback','reported_deg':0}},
            'images':{'low':frame},'frames':{'low':frame},'settle_reset_count':0}
        saved = copy.deepcopy(payload)
        result, _, _ = project('observe_pocket3_at',payload)
        for key in ('state_before','control_results','axis_confirmations','frames','state_confirmed_monotonic_ns'):
            self.assertNotIn(key,result)
        self.assertFalse(result['physical_arrival_confirmed'])
        self.assertEqual(result['confirmation'],'state_readback')
        self.assertEqual(result['requested_position'],payload['requested_position'])
        self.assertEqual(result['reported_position'],position)
        self.assertEqual(result['state_after']['stamp_ns'],210)
        self.assertEqual(result['state_confirmed_at_unix_ns'],200)
        self.assertEqual(result['images']['low']['stamp_ns'],220)
        self.assertTrue(result['images']['low']['post_aim_frame'])
        self.assertEqual(result['images']['low']['new_external_flag'],'keep')
        self.assertEqual(payload,saved)

    def test_failure_keeps_stage_uncertainty_and_differing_streams(self):
        payload = {'ok':False,'stage':'confirm_pan','failure_stage':'confirm_pan','waiting_axis':'pan_deg',
            'wait_reason':'control_response','error_code':'observation_timeout','error':'outcome unknown',
            'outcome_unknown':True,'command_outcome_unknown':True,'may_have_applied':True,
            'control_results':[{'ok':False,'outcome':'unknown','may_have_applied':True,'error':'timeout'}],
            'state_before':{'ok':True,'fresh':True,'connected':True,'position':{'pan_deg':0}},
            'state_after':{'ok':False,'fresh':False,'error':'stale'},
            'images':{'low':{'ok':False,'upstream_ok':True,'error':'stale','stamp_ns':100}},
            'frames':{'low':{'ok':True,'stamp_ns':99}}}
        result, _, _ = project('observe_pocket3_at',payload)
        self.assertEqual(result,payload)

    def test_new_control_or_state_fields_are_not_lost_as_debug(self):
        state = {'ok':True,'fresh':True,'connected':True,'position':{'pan_deg':0},'new_external_issue':'warn'}
        controls = [{'ok':True,'success':True,'outcome':'accepted','new_outcome_detail':'recheck'}]
        payload = {'ok':True,'stage':'complete','state_before':state,'state_after':state,
                   'reported_position':{'pan_deg':0},'control_results':controls,
                   'axis_confirmations':{'pan_deg':{'confirmation':'state_readback','new_quality':'unknown'}}}
        result, _, _ = project('observe_pocket3_at',payload)
        self.assertEqual(result,payload)

    def test_success_flag_does_not_hide_invalid_nested_state(self):
        state = {'ok':True,'fresh':True,'connected':True,'valid':False,'position':{'pan_deg':0}}
        payload = {'ok':True,'stage':'complete','state_before':state,'state_after':state,
                   'reported_position':{'pan_deg':0}}
        result, _, _ = project('observe_pocket3_at',payload)
        self.assertEqual(result,payload)

    def test_unknown_nested_state_position_or_control_is_kept(self):
        state = {'ok':True,'fresh':True,'connected':True,
                 'position':{'pan_deg':0,'new_axis_quality':'uncertain'}}
        payload = {'ok':True,'stage':'complete','state_before':state,
                   'control_results':[{'ok':True,'success':True,'outcome':'accepted','control':'new_axis'}],
                   'axis_confirmations':{'new_axis':{'confirmation':'state_readback','reported_deg':0}}}
        result, _, _ = project('observe_pocket3_at',payload)
        self.assertEqual(result,payload)

    def test_pocket_state_preserves_controls_ranges_validity_and_frame(self):
        payload = {'ok':True,'fresh':True,'stamp_ns':2_000_000_003,'receive_time_ns':55,
            'header':{'stamp':{'sec':2,'nanosec':3},'frame_id':'camera_device'},
            'angle_reference':'device_uncalibrated','roll_valid':False,
            'controls':{'pan_deg':{'value':.2,'minimum':-35,'maximum':215,'step':1,'writable':True}},
            'zoom_ratio_calibrated':False,'new_field':'keep'}
        result, _, _ = project('observe_pocket3_state',payload)
        self.assertNotIn('header',result)
        self.assertNotIn('receive_time_ns',result)
        self.assertEqual(result['frame_id'],'camera_device')
        self.assertEqual(result['controls'],payload['controls'])
        self.assertFalse(result['roll_valid'])
        self.assertFalse(result['zoom_ratio_calibrated'])
        self.assertEqual(result['new_field'],'keep')

    def test_action_arguments_and_unknown_control_receipt_are_unchanged(self):
        payload = {'ok':False,'outcome':'unknown','may_have_applied':True,'requested_value':50,
                   'physical_arrival_confirmed':False,'request_id':'same-request','error':'timeout'}
        result, original, projected = project('set_pocket3_control',payload,{'control':'pan_deg','value':50})
        self.assertEqual(result,payload)
        self.assertEqual(original,projected)

    def test_unknown_tools_or_unpaired_outputs_stay_byte_for_byte(self):
        raw = ' { "ok" : true, "owner_id" : "original", "views" : {"local":{},"overview":{}} } '
        original = [{'type':'function_call','call_id':'x','name':'memory_read','arguments':'{}'},
                    {'type':'function_call_output','call_id':'x','output':raw},
                    {'type':'function_call_output','call_id':'missing','output':raw},
                    {'role':'user','content':raw}]
        projected = compact_tool_outputs(original)
        self.assertEqual(original,projected)
        self.assertIsNot(original,projected)
        self.assertIsNot(original[1],projected[1])

    def test_images_manual_blocks_and_non_json_text_are_preserved(self):
        call = {'type':'function_call','call_id':'x','name':'observe_lidar','arguments':'{}'}
        blocks = [{'type':'input_image','image_url':'data:image/png;base64,aGVsbG8='},
                  {'type':'input_text','text':'not json'},
                  {'type':'input_text','text':json.dumps({'type':'tool_manual','text':'keep all'})}]
        items = [call,{'type':'function_call_output','call_id':'x','output':blocks}]
        self.assertEqual(compact_tool_outputs(items),items)

    def test_mcp_wrapper_and_json_string_transport_are_supported(self):
        data = {'ok':True,'owner_id':'internal','pose':{'x':1,'y':2,'yaw':0}}
        block = {'type':'text','text':json.dumps(data)}
        wrapper = {'content':[block],'structuredContent':data,'isError':False,'_meta':{'new':'keep'}}
        items = [{'type':'function_call','call_id':'x','name':'vln/observe_lidar','arguments':'{}'},
                 {'type':'function_call_output','call_id':'x','output':json.dumps(wrapper)}]
        projected = compact_tool_outputs(items)
        result = json.loads(projected[1]['output'])
        self.assertNotIn('owner_id',json.loads(result['content'][0]['text']))
        self.assertNotIn('owner_id',result['structuredContent'])
        self.assertEqual(result['_meta'],{'new':'keep'})
        self.assertFalse(result['isError'])

    def test_conflicting_call_ids_are_not_used_for_projection(self):
        items = [{'type':'function_call','call_id':'same','name':'observe_lidar','arguments':'{}'},
                 {'type':'function_call','call_id':'same','name':'memory_read','arguments':'{}'},
                 {'type':'function_call_output','call_id':'same','output':'{"ok":true,"owner_id":"keep"}'}]
        self.assertEqual(compact_tool_outputs(items),items)

    def test_large_unknown_business_value_is_preserved_without_any_limit(self):
        payload = {'ok':True,'new_business_note':'original evidence '*2000}
        result, _, _ = project('observe_lidar',payload)
        self.assertEqual(result,payload)

    def test_visible_exact_map_snapshot_carries_geometry_once(self):
        geometry = {'xmin':-5,'xmax':5,'ymin':-4,'ymax':4,'pixels_per_metre':40,
                    'plot_rect':[60,65,920,605],'x_right':True,'y_up':True}
        pose = {'x':1.1,'y':2.7,'yaw':2.4}
        data = {'ok':True,'fresh':True,'view':'overview','map_session_id':'M1',
                'stamp_ns':100,'pose_stamp_ns':101,'pose':pose,'views':{'overview':geometry}}
        metadata = {key:copy.deepcopy(data[key]) for key in ('map_session_id','view','stamp_ns','pose_stamp_ns','pose','views')}
        metadata['sensor'] = 'lidar_map'
        items = project('observe_lidar',data)[1]
        images = {'role':'user','content':[
            {'type':'input_text','text':'本次实际输入图片：'+json.dumps({'metadata':metadata})},
            {'type':'input_image','image_url':'data:image/png;base64,unchanged'}]}
        items.append(images)
        projected = compact_tool_outputs(items)
        result = json.loads(projected[1]['output'][0]['text'])
        self.assertNotIn('views',result)
        self.assertNotIn('pose',result)
        self.assertNotIn('pose_stamp_ns',result)
        self.assertEqual(projected[2],images)
        metadata['stamp_ns'] = 99
        items[-1]['content'][0]['text'] = '本次实际输入图片：'+json.dumps({'metadata':metadata})
        result = json.loads(compact_tool_outputs(items)[1]['output'][0]['text'])
        self.assertEqual(result['views']['overview'],geometry)
        self.assertEqual(result['pose'],pose)

    def test_success_can_omit_known_empty_fields_but_failure_cannot(self):
        success = {'ok':True,'fresh':True,'active_goal':None,'pending_goal':None,'last_goal':None,
                   'distances':{'travelled_m':0,'goal_straight_line_m':None,'active_path_remaining_m':None},
                   'new_external_empty':None}
        result, _, _ = project('observe_lidar',success)
        self.assertNotIn('active_goal',result)
        self.assertEqual(result['distances'],{'travelled_m':0})
        self.assertIn('new_external_empty',result)
        failure = dict(success,ok=False,error='map_not_ready')
        result, _, _ = project('observe_lidar',failure)
        self.assertIn('active_goal',result)
        self.assertIsNone(result['distances']['goal_straight_line_m'])
        pocket = {'ok':False,'stage':'read_images','failure_stage':'read_images',
                  'control_results':[],'state_after':None,'images':{},'frames':{},
                  'command_outcome_unknown':True,'may_have_applied':True}
        result, _, _ = project('observe_pocket3_at',pocket)
        self.assertEqual(result,pocket)

    def test_memory_directory_keeps_only_useful_recent_fields_without_filling(self):
        value = {'task_id':'internal','counts':{'records':3,'images':0},'round_range':{'min':0,'max':1},
                 'recent':[{'record_id':'r1','task_id':'internal','kind':'tool_result','cycle':0,'source':'camera',
                            'created_at_ns':200,'refs':['r0'],'image_ids':[]},
                           {'record_id':'r2','kind':'image','cycle':1,'image_ids':['i1']}]}
        original = copy.deepcopy(value)
        result = compact_memory_overview(value)
        self.assertNotIn('task_id',result)
        self.assertEqual(result['counts'],value['counts'])
        self.assertEqual(result['round_range'],value['round_range'])
        self.assertEqual(result['recent'],[
            {'record_id':'r1','kind':'tool_result','cycle':0,'source':'camera'},
            {'record_id':'r2','kind':'image','cycle':1,'image_ids':['i1']}])
        self.assertEqual(value,original)
        self.assertEqual(compact_memory_overview({}),{})

    def test_navigation_projection_keeps_session_and_model_status_without_raw_payloads(self):
        value = {'ok':True,'ready':True,'fresh':True,'map_session_id':'M1','control_epoch':44,
                 'pose':{'x':1,'y':2,'yaw':0},'frame_id':'map','pose_stamp_ns':10,'observation_stamp_ns':9,
                 'health':{'map':True,'lio':True},'operator_paused':False,
                 'images':{'raw':'original'},'trajectory':list(range(100)),
                 'path':[1],'planning_path':[2],'new_external_warning':'keep'}
        original = copy.deepcopy(value)
        result = compact_navigation_state(value)
        self.assertEqual(result['map_session_id'],'M1')
        self.assertEqual(result['pose'],value['pose'])
        self.assertEqual(result['health'],value['health'])
        self.assertEqual(result['new_external_warning'],'keep')
        self.assertFalse(result['operator_paused'])
        for name in ('images','trajectory','path','planning_path','control_epoch'):
            self.assertNotIn(name,result)
        self.assertEqual(value,original)

    def test_successful_pocket_preserves_null_unknown_fields_and_handles_missing_controls(self):
        payload = {'ok':True,'stage':'complete','failure_stage':None,'waiting_axis':None,
                   'control_results':None,'pending_axes':[],'new_external_field':None,
                   'confirmation':'state_readback','physical_arrival_confirmed':False}
        result, _, _ = project('observe_pocket3_at',payload)
        self.assertNotIn('failure_stage',result)
        self.assertNotIn('pending_axes',result)
        self.assertNotIn('control_results',result)
        self.assertIn('new_external_field',result)
        self.assertFalse(result['physical_arrival_confirmed'])


if __name__ == '__main__':
    unittest.main()
