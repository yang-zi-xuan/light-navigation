"""Model-only receipt compaction, without ROS, SDK, API or live hardware."""
import copy
import json
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from agent_harness.model_projection import compact_tool_outputs, compact_memory_overview


def project(tool, value, arguments=None):
    call = {"type":"function_call", "call_id":"call1", "name":tool,
            "arguments":json.dumps(arguments or {})}
    output = {"type":"function_call_output", "call_id":"call1",
              "output":[{"type":"input_text", "text":json.dumps(value)}]}
    items = [call, output]
    result = compact_tool_outputs(items)
    return json.loads(result[1]["output"][0]["text"]), items, result


class ProjectionTests(unittest.TestCase):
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
        call = {'type':'function_call','call_id':'x','name':'observe_pocket3_state','arguments':'{}'}
        blocks = [{'type':'input_image','image_url':'data:image/png;base64,aGVsbG8='},
                  {'type':'input_text','text':'not json'},
                  {'type':'input_text','text':json.dumps({'type':'tool_manual','text':'keep all'})}]
        items = [call,{'type':'function_call_output','call_id':'x','output':blocks}]
        self.assertEqual(compact_tool_outputs(items),items)

    def test_mcp_wrapper_and_json_string_transport_are_supported(self):
        data = {'ok':True,'receive_time_ns':123,'stamp_ns':124}
        block = {'type':'text','text':json.dumps(data)}
        wrapper = {'content':[block],'structuredContent':data,'isError':False,'_meta':{'new':'keep'}}
        items = [{'type':'function_call','call_id':'x','name':'vln/observe_pocket3_state','arguments':'{}'},
                 {'type':'function_call_output','call_id':'x','output':json.dumps(wrapper)}]
        projected = compact_tool_outputs(items)
        result = json.loads(projected[1]['output'])
        self.assertNotIn('receive_time_ns',json.loads(result['content'][0]['text']))
        self.assertNotIn('receive_time_ns',result['structuredContent'])
        self.assertEqual(result['_meta'],{'new':'keep'})
        self.assertFalse(result['isError'])

    def test_conflicting_call_ids_are_not_used_for_projection(self):
        items = [{'type':'function_call','call_id':'same','name':'observe_pocket3_state','arguments':'{}'},
                 {'type':'function_call','call_id':'same','name':'memory_read','arguments':'{}'},
                 {'type':'function_call_output','call_id':'same','output':'{"ok":true,"owner_id":"keep"}'}]
        self.assertEqual(compact_tool_outputs(items),items)

    def test_large_unknown_business_value_is_preserved_without_any_limit(self):
        payload = {'ok':True,'new_business_note':'original evidence '*2000}
        result, _, _ = project('observe_pocket3_state',payload)
        self.assertEqual(result,payload)

    def test_pocket_failure_does_not_omit_known_empty_fields(self):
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
