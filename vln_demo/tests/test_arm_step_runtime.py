"""Exercise regular-mode stance adjustments via public tools and a simulated bridge."""
import asyncio
import copy
import time
import unittest
from unittest.mock import patch

from agent_harness.codex_runtime import RobotRuntime
from test_codex_runtime import Backend
from test_arm_handback import sample as lowered_arm


class ArmStepBackend(Backend):
    def __init__(self):
        super().__init__()
        self.owner = None
        self.reservation = '1701'
        self.step_sequence = 0
        self.arm = {**lowered_arm(),
                    'controller': {'arm_regular_reserved': True, 'arm_sdk_available': True,
                                   'state': 'walking', 'fsm_id': 501, 'fsm_mode': 1}}
        self.steps = {}
        self.hide_start_reply = False
        self.hide_query_reply = False
        self.hide_cancel_reply = False

    def request(self, payload, timeout_ms=0):
        if not isinstance(payload, dict) or not payload.get('op', '').startswith('arm_'):
            return super().request(payload, timeout_ms)
        self.calls.append(dict(payload))
        op = payload['op']
        if op == 'arm_state':
            result = {'ok': True, 'arm': dict(self.arm)}
            if self.owner == payload.get('owner') and self.reservation:
                result['arm_reservation_id'] = self.reservation
                self.step_sequence = time.monotonic_ns()
                result['arm_step_sequence'] = self.step_sequence
            return result
        if op == 'arm_release':
            self.arm = {'engaged': False, 'state': 'released'}
            self.reservation = None
            for rid in self.steps:
                self.steps[rid] = 'interrupted'
            return {'ok': True, 'accepted': True, 'arm': self.arm,
                    'released': True, 'mode_restore_confirmed': True}
        if op == 'arm_cancel':
            return {'ok': True, 'accepted': True, 'cancelled': True}
        if op not in {'arm_step', 'arm_step_query', 'arm_step_cancel'}:
            raise AssertionError('unexpected bridge operation ' + op)
        if not self.reservation or payload.get('reservation_id') != self.reservation or payload.get('owner') != self.owner:
            return {'ok': False, 'accepted': False, 'dispatched': False, 'error': 'reservation_mismatch'}
        rid = payload['id']
        if op == 'arm_step':
            self.steps.setdefault(rid, 'executing')
            if self.hide_start_reply:
                return {'ok': False, 'error': 'bridge_timeout', 'transport_unknown': True}
        if op == 'arm_step_cancel':
            self.steps[rid] = 'interrupted'
            if self.hide_cancel_reply:
                return {'ok': False, 'error': 'bridge_timeout', 'outcome_unknown': True}
        if op == 'arm_step_query' and self.hide_query_reply:
            return {'ok': False, 'error': 'bridge_timeout', 'transport_unknown': True}
        if (op == 'arm_step_query' and not self.hide_start_reply and self.steps[rid] == 'executing'
                and len(self.calls_for('arm_step_query')) >= 2):
            self.steps[rid] = 'finished'
        status = self.steps[rid]
        return {'ok': status != 'interrupted', 'accepted': True, 'status': status,
                'displacement_verified': False}

    def calls_for(self, op):
        return [call for call in self.calls if isinstance(call, dict) and call.get('op') == op]


class ArmStepRuntimeTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.bridge = ArmStepBackend()
        self.runtime = RobotRuntime(request=self.bridge.request, controller='official')
        self.bridge.owner = self.runtime.arm_owner()
        self.runtime.arm_engaged = True

    async def step(self, rid='step', **axes):
        return await self.runtime.arm_step({'request_id': rid, 'reason': '调站位', **axes})

    async def query(self, rid='step'):
        return await self.runtime.arm_step_update(self.runtime.records[rid], 'arm_step_query')

    async def test_same_arm_lease_accepts_while_arm_lock_is_busy(self):
        self.bridge.arm['state'] = 'moving'
        async with self.runtime.arm_lock:
            reply = await asyncio.wait_for(self.step(forward_m=0.03, left_m=-0.04, turn_deg=2), 1)
        self.assertTrue(reply['accepted'], reply)
        self.assertEqual(reply['status'], 'executing')
        self.assertFalse(self.bridge.calls_for('arm_step_query'))
        probe, = self.bridge.calls_for('arm_state')
        start, = self.bridge.calls_for('arm_step')
        self.assertEqual(probe['owner'], self.runtime.arm_owner())
        self.assertEqual(start['owner'], probe['owner'])
        self.assertEqual(start['reservation_id'], self.bridge.reservation)
        self.assertIs(type(start['id']), int)
        self.assertGreater(start['id'], 0)
        self.assertEqual(start['id'], self.bridge.step_sequence, 'the SDK outlet and client can use different clocks')
        self.assertEqual([start[k] for k in ('forward_m', 'left_m', 'turn_deg')], [0.03, -0.04, 2])
        self.assertFalse(self.bridge.motions(), 'stance adjustment entered the ordinary navigation path')
        self.assertIs(reply.get('displacement_verified'), False)
        self.assertFalse(reply.get('arrived'), 'open-loop acceptance claimed measured arrival')

    async def test_missing_or_foreign_lease_and_releasing_arm_cannot_start_step(self):
        for rid, reservation, owner, arm_state in (
            ('missing', None, self.runtime.arm_owner(), 'holding'),
            ('foreign', '1701', 'another-session', 'holding'),
            ('releasing', '1701', self.runtime.arm_owner(), 'releasing'),
            ('released', '1701', self.runtime.arm_owner(), 'released'),
        ):
            with self.subTest(rid=rid):
                self.bridge.reservation, self.bridge.owner = reservation, owner
                self.bridge.arm.update(state=arm_state, engaged=arm_state != 'released')
                self.assertFalse((await self.step(rid, left_m=.02))['ok'])
        self.assertFalse(self.bridge.calls_for('arm_step'))
        self.assertFalse(self.bridge.calls_for('arm_engage'), 'a step acquired a new arm reservation')

    async def test_bounds_zero_and_custom_controller_refused(self):
        for i, args in enumerate(({}, {'turn_deg': 0}, {'forward_m': -.101}, {'turn_deg': 10.001},
                                  {'forward_m': .08, 'left_m': -.08})):
            with self.subTest(args=args):
                self.assertFalse((await self.step('invalid' + str(i), **args))['ok'])
        custom = RobotRuntime(request=self.bridge.request, controller='custom')
        reply, _ = await custom.call('robot_arm_step', {'request_id': 'custom', 'reason': '调站位', 'left_m': .02})
        self.assertFalse(reply['ok'])
        self.assertFalse(self.bridge.calls_for('arm_step'))

    async def test_lost_reply_replay_and_query_never_repeat_motion(self):
        self.bridge.hide_start_reply = self.bridge.hide_query_reply = True
        receipt = await self.step(forward_m=.02)
        self.assertFalse(receipt['ok'], receipt)
        wire_id, = self.bridge.steps
        self.runtime = RobotRuntime(request=self.bridge.request, controller='official',
                                    saved=copy.deepcopy(self.runtime.export()))
        await self.query()
        replay = await self.step(forward_m=.02)
        self.assertTrue(replay.get('replayed'), replay)
        conflict = await self.step(forward_m=.03)
        self.assertFalse(conflict['ok'])
        self.bridge.hide_query_reply = False
        self.bridge.steps[wire_id] = 'finished'
        final = await self.query()
        self.assertEqual(final['status'], 'finished', final)
        self.assertTrue(final['ok'])
        self.assertFalse(final.get('arrived'))
        self.assertEqual(len(self.bridge.calls_for('arm_step')), 1)
        for call in self.bridge.calls_for('arm_step_query'):
            self.assertEqual((call['id'], call['reservation_id']), (wire_id, '1701'))

    async def test_global_stop_cancels_a_step_even_if_start_ack_is_lost(self):
        self.bridge.hide_start_reply = True
        await self.step(left_m=.02)
        wire_id, = self.bridge.steps
        await self.runtime.arm_stop('停下')
        cancel, = self.bridge.calls_for('arm_step_cancel')
        self.assertEqual((cancel['id'], cancel['owner'], cancel['reservation_id']),
                         (wire_id, self.runtime.arm_owner(), '1701'))
        self.assertTrue(self.bridge.calls_for('arm_cancel'))
        self.assertEqual(self.bridge.steps[wire_id], 'interrupted')
        latest = await self.query()
        self.assertIn(latest['status'], ('interrupted', 'cancelled'), latest)
        self.assertFalse(latest.get('arrived'))

    async def test_zero_velocity_refusal_does_not_confirm_a_stop(self):
        self.bridge.hide_start_reply = True
        await self.step(left_m=.02)
        original_rpc = self.runtime.rpc

        async def refused_zero(payload, *args, **kwargs):
            if payload.get('op') in ('arm_step_cancel', 'arm_step_query'):
                return {'ok': False, 'accepted': True, 'status': 'interrupted', 'stop_unconfirmed': True}
            return await original_rpc(payload, *args, **kwargs)

        with patch.object(self.runtime, 'rpc', side_effect=refused_zero):
            stopped = await self.runtime.arm_stop('停下')
            self.assertFalse(stopped['ok'])
            receipt = await self.query()
            self.assertTrue(receipt['stop_unconfirmed'])
            self.assertTrue(receipt['command_outcome_unknown'])
            self.assertFalse((await self.step('next', left_m=.03))['ok'])
        self.assertEqual(len(self.bridge.calls_for('arm_step')), 1)

    async def test_confirmed_handback_closes_prior_unknown_without_claiming_its_result(self):
        self.bridge.hide_start_reply = self.bridge.hide_cancel_reply = True
        await self.step('old', left_m=.02)
        released = await self.runtime.arm_release({'reason': '交还手臂', 'request_id': 'release'})
        self.assertTrue(released['ok'] and released['released'], released)
        previous = await self.query('old')
        self.assertTrue(previous.get('command_outcome_unknown'), previous)
        old_id, = self.bridge.steps
        old_cancels = [c for c in self.bridge.calls_for('arm_step_cancel') if c['id'] == old_id]
        self.bridge.reservation = '1702'
        self.bridge.arm.update(state='holding', engaged=True)
        self.runtime.arm_engaged = True
        self.bridge.hide_cancel_reply = False
        await self.step('new', forward_m=.02)
        stopped = await self.runtime.arm_stop('停止当前走位')
        self.assertTrue(stopped['ok'], stopped)
        self.assertEqual((await self.query('new'))['status'], 'interrupted')
        self.assertEqual([c for c in self.bridge.calls_for('arm_step_cancel') if c['id'] == old_id], old_cancels)

    async def test_delayed_preflight_cannot_send_after_release_or_stop(self):
        for tool in ('robot_arm_release', 'robot_stop'):
            with self.subTest(tool=tool):
                if tool == 'robot_stop':
                    self.bridge.reservation = '1702'
                    self.bridge.arm.update(engaged=True, state='holding')
                    self.runtime.arm_engaged = True
                seen, deliver = asyncio.Event(), asyncio.Event()
                original_rpc = self.runtime.rpc

                async def delay_state(payload, *args, **kwargs):
                    result = await original_rpc(payload, *args, **kwargs)
                    if payload.get('op') == 'arm_state' and payload.get('owner') and not seen.is_set():
                        seen.set()
                        await deliver.wait()
                    return result

                request = {'reason': '停止走位'}
                if tool == 'robot_arm_release':
                    request['request_id'] = 'release'
                with patch.object(self.runtime, 'rpc', side_effect=delay_state):
                    task = asyncio.create_task(self.step(tool + '-race', forward_m=.02))
                    try:
                        await asyncio.wait_for(seen.wait(), 1)
                        operation = (self.runtime.arm_release(request) if tool == 'robot_arm_release'
                                     else self.runtime.arm_stop(request['reason']))
                        await asyncio.wait_for(operation, 1)
                    finally:
                        deliver.set()
                        result = await asyncio.wait_for(task, 1)
                self.assertFalse(result.get('ok'), result)
                self.assertFalse(self.bridge.steps)

    async def test_late_start_ack_cannot_reopen_a_cancelled_step(self):
        sent, deliver = asyncio.Event(), asyncio.Event()
        original_rpc = self.runtime.rpc

        async def delay_start_reply(payload, *args, **kwargs):
            result = await original_rpc(payload, *args, **kwargs)
            if payload.get('op') == 'arm_step':
                sent.set()
                await deliver.wait()
            return result

        with patch.object(self.runtime, 'rpc', side_effect=delay_start_reply):
            task = asyncio.create_task(self.step(turn_deg=-3))
            try:
                await asyncio.wait_for(sent.wait(), 1)
                stopped = await self.runtime.arm_stop('停止当前走位')
                self.assertTrue(stopped['ok'], stopped)
            finally:
                deliver.set()
                result = await asyncio.wait_for(task, 1)
        self.assertEqual(result['status'], 'interrupted', result)
        self.assertEqual((await self.query())['status'], 'interrupted')
