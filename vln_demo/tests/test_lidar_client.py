"""Offline transport contracts; no ROS, HTTP or real movement."""
import asyncio
import unittest
from agent_harness.lidar_client import LidarClient, transient_api_error


class LidarClientTests(unittest.IsolatedAsyncioTestCase):
    async def test_submit_binds_epoch_optional_yaw_and_acceptance_is_not_arrival(self):
        calls = []
        def request(body):
            calls.append(body)
            if body["op"] == "lidar_state":
                return {"ok": True, "map_session_id": "map1", "control_epoch": 7, "manual_latched": False}
            return {"ok": True, "accepted": True, "status": "accepted"}
        client = LidarClient("task1", request)
        result = await client.submit({"x": 2, "y": 3, "reason": "门口"}, {"map_session_id": "map1", "control_epoch": 7})
        self.assertTrue(result["accepted"])
        self.assertEqual(result["status"], "accepted")
        self.assertFalse(calls[-1]["has_yaw"])
        self.assertEqual(calls[-1]["control_epoch"], 7)
        self.assertEqual(calls[-1]["owner_id"], "task1")
        self.assertTrue(calls[-1]["goal_id"])

    async def test_submit_uses_metadata_without_state_preflight_and_receiver_handles_manual(self):
        calls = []
        def request(body):
            calls.append(body)
            return {'ok': True, 'accepted': True, 'status': 'accepted'}
        client = LidarClient('task1', request)
        result = await client.submit({'x': 2, 'y': 3}, {'map_session_id': 'old', 'control_epoch': 7})
        self.assertTrue(result['accepted'])
        self.assertEqual([c['op'] for c in calls], ['set_lidar_goal'])
        self.assertEqual(calls[-1]['map_session_id'], 'old')
        calls.clear()
        client = LidarClient('task2', lambda body: (calls.append(body) or {'ok': False, 'accepted': False, 'error': 'manual_takeover'}))
        result = await client.submit({'x': 2, 'y': 3}, None)
        self.assertFalse(result['accepted'])
        self.assertEqual(result['error'], 'manual_takeover')
        self.assertEqual([c['op'] for c in calls], ['set_lidar_goal'])

    async def test_transport_ambiguity_queries_same_id_and_never_resubmits(self):
        calls = []
        found = False
        def request(body):
            calls.append(body)
            if body["op"] == "lidar_state":
                return {"ok": True, "map_session_id": "map1", "control_epoch": 7}
            if body["op"] == "query_lidar_goal":
                return {"ok": True, "found": found, "accepted": True} if found else {"ok": True, "found": False}
            return {"ok": False, "accepted": False, "error": "bridge_unavailable"}
        client = LidarClient("task1", request)
        binding = {"map_session_id": "map1", "control_epoch": 7}
        first = await client.submit({"x": 2, "y": 3}, binding)
        self.assertTrue(first["command_outcome_unknown"])
        self.assertEqual(calls[-1]["goal_id"], calls[-2]["goal_id"])
        await client.submit({"x": 5, "y": 6}, binding)
        self.assertEqual(sum(c["op"] == "set_lidar_goal" for c in calls), 1)
        found = True
        await client.reconcile()
        self.assertIsNone(client.unresolved_goal_id)
        await client.cancel("explicit_stop")
        self.assertEqual(calls[-1]["op"], "cancel_lidar_goal")
        self.assertEqual(calls[-1]["owner_id"], "task1")

    async def test_unknown_goal_is_tombstoned_when_handheld_changes_epoch(self):
        calls, epoch, cancelled = [], [7], [False]
        def request(body):
            calls.append(body)
            if body["op"] == "lidar_state":
                return {"ok": True, "map_session_id": "map1", "control_epoch": epoch[0]}
            if body["op"] == "cancel_lidar_goal":
                cancelled[0] = True
                return {"ok": True, "cancelled": False}
            if body["op"] == "query_lidar_goal":
                return {"ok": True, "found": cancelled[0], "accepted": False}
            return {"ok": False, "error": "navigation_service_timeout"}
        client = LidarClient("task1", request)
        await client.submit({"x": 2, "y": 3}, {"map_session_id": "map1", "control_epoch": 7})
        goal_id = client.unresolved_goal_id
        epoch[0] = 8
        await client.reconcile()
        self.assertIsNone(client.unresolved_goal_id)
        cancellation = next(c for c in calls if c["op"] == "cancel_lidar_goal")
        self.assertEqual(cancellation["goal_id"], goal_id)
        self.assertEqual(sum(c["op"] == "set_lidar_goal" for c in calls), 1)

    async def test_stop_cancels_unresolved_id_and_current_scope_without_closing_future_requests(self):
        for explicit_ok in (True, False):
            calls = []
            def request(body):
                calls.append(body)
                return {'ok': explicit_ok or not body['goal_id'], 'cancelled': False}
            client = LidarClient('task', request)
            client.dispatched, client.unresolved_goal_id = True, 'uncertain-id'
            result = await client.cancel('explicit stop')
            self.assertEqual([body['goal_id'] for body in calls], ['uncertain-id', ''])
            self.assertEqual(result['ok'], explicit_ok)
            self.assertEqual(client.unresolved_goal_id, None if explicit_ok else 'uncertain-id')
            if not explicit_ok:
                self.assertTrue(result['command_outcome_unknown'])

    def test_retry_only_transient_api_failures(self):
        for status in (408, 429, 500, 503):
            exc = RuntimeError("offline")
            exc.status_code = status
            self.assertTrue(transient_api_error(exc))
        self.assertFalse(transient_api_error(ValueError("bad credentials or invalid model output")))

    async def test_handoff_of_accepted_goal_does_not_send_control_or_query(self):
        calls = []
        def request(body):
            calls.append(body)
            if body["op"] == "lidar_state":
                return {"ok": True, "map_session_id": "map1", "control_epoch": 7}
            return {"ok": True, "accepted": True}
        client = LidarClient("task1", request)
        accepted = await client.submit({"x": 2, "y": 3}, {"map_session_id": "map1", "control_epoch": 7})
        before = len(calls)
        receipt = await client.handoff()
        self.assertEqual(len(calls), before)
        self.assertEqual(receipt["last_accepted_goal_id"], accepted["goal_id"])
        self.assertFalse(receipt["automatic_cancel"])
        self.assertEqual(receipt["execution_owner"], "lidar")

    async def test_handoff_fences_only_unknown_submission_keeps_acknowledged_goal(self):
        calls, submitted = [], []
        def request(body):
            calls.append(body)
            if body["op"] == "lidar_state":
                return {"ok": True, "map_session_id": "map1", "control_epoch": 7}
            if body["op"] == "set_lidar_goal":
                submitted.append(body["goal_id"])
                return {"ok": True, "accepted": True} if len(submitted) == 1 else {"ok": False, "error": "bridge_unavailable"}
            if body["op"] == "query_lidar_goal":
                return {"ok": False, "error": "bridge_unavailable"}
            if body["op"] == "cancel_lidar_goal":
                return {"ok": True, "cancelled": False}
            raise AssertionError(body)
        client = LidarClient("task1", request)
        binding = {"map_session_id": "map1", "control_epoch": 7}
        await client.submit({"x": 2, "y": 3}, binding)
        await client.submit({"x": 3, "y": 4}, binding)
        self.assertIsNotNone(client.unresolved_goal_id)
        receipt = await client.handoff()
        self.assertTrue(receipt["ok"])
        self.assertEqual(receipt["last_accepted_goal_id"], submitted[0])
        self.assertEqual(receipt["unresolved_goal_id"], submitted[1])
        cancels = [c for c in calls if c["op"] == "cancel_lidar_goal"]
        self.assertEqual(len(cancels), 1)
        self.assertEqual(cancels[0]["goal_id"], submitted[1])
        self.assertNotEqual(cancels[0]["goal_id"], "")
        self.assertIsNone(client.unresolved_goal_id)

    async def test_failed_handoff_fence_preserves_unknown_status(self):
        client = LidarClient("task1", lambda body: {"ok": False, "error": "offline"})
        client.dispatched, client.unresolved_goal_id = True, "unknown1"
        receipt = await client.handoff()
        self.assertFalse(receipt["ok"])
        self.assertEqual(client.unresolved_goal_id, "unknown1")
        self.assertIsNone(receipt["last_accepted_goal_id"])

    async def test_reconciled_acceptance_is_recorded_in_handoff(self):
        def request(body):
            self.assertEqual(body["op"], "query_lidar_goal")
            return {"ok": True, "found": True, "accepted": True, "status": "tracking"}
        client = LidarClient("task1", request)
        client.dispatched, client.unresolved_goal_id = True, "resolved1"
        await client.reconcile()
        receipt = await client.handoff()
        self.assertEqual(receipt["last_accepted_goal_id"], "resolved1")
        self.assertNotIn("unresolved_fence", receipt)

    async def test_cancelled_transport_is_fenced_by_id_on_handoff(self):
        client = LidarClient("task1", lambda body: None)
        started = asyncio.Event()
        calls = []
        async def rpc(operation, **arguments):
            calls.append({"op": operation, **arguments})
            if operation == "lidar_state":
                return {"ok": True, "map_session_id": "map1", "control_epoch": 7}
            if operation == "set_lidar_goal":
                started.set()
                await asyncio.Event().wait()
            return {"ok": True, "cancelled": False}
        client.rpc = rpc
        task = asyncio.create_task(client.submit({"x": 2, "y": 3},
                                  {"map_session_id": "map1", "control_epoch": 7}))
        await asyncio.wait_for(started.wait(), 1)
        task.cancel()
        with self.assertRaises(asyncio.CancelledError):
            await task
        goal_id = client.goal_id
        self.assertEqual(client.unresolved_goal_id, goal_id)
        receipt = await client.handoff()
        self.assertTrue(receipt["ok"])
        self.assertEqual(calls[-1]["op"], "cancel_lidar_goal")
        self.assertEqual(calls[-1]["goal_id"], goal_id)
        self.assertIsNone(client.unresolved_goal_id)
