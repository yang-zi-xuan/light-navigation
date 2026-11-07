"""Writes held during a navigation restart: order, identity, expiry and cancel."""
import unittest

from agent_harness.lidar_deferred import DeferredWrites, WRITE_OPS, request_key


def write(rid, owner="alice", op="manage_lidar_queue_v2", **extra):
    return {"op": op, "owner_id": owner, "request_id": rid, "operation": 1, "waypoint_id": rid,
            "x": 1.0, "y": 2.0, "has_yaw": False, "yaw": 0.0, "reason": "test", **extra}


class DeferredWritesTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        self.deferred = DeferredWrites(clock=lambda: self.now, capacity=3, max_age_s=30.0)

    def test_receipt_is_definitive_ordered_and_tagged_with_the_observed_session(self):
        first = self.deferred.offer(write("a"), "session-1")
        second = self.deferred.offer(write("b"), "session-1")
        self.assertEqual(first["status"], "deferred")
        self.assertTrue(first["ok"] and first["accepted"] and first["deferred"])
        self.assertEqual(first["map_session_id"], "session-1")
        self.assertEqual((first["deferred_position"], second["deferred_position"]), (0, 1))
        self.assertEqual([entry["key"] for entry in self.deferred.pending()], ["a", "b"])
        self.assertTrue(self.deferred.has_pending())
        self.assertEqual(self.deferred.query("a")["deferred_status"], "pending")
        self.assertTrue(self.deferred.query("a")["found"])
        self.assertIsNone(self.deferred.query("unknown"))

    def test_identical_retry_replays_and_an_edit_conflicts(self):
        self.deferred.offer(write("a"), "s")
        again = self.deferred.offer(write("a"), "s")
        self.assertTrue(again["replayed"])
        self.assertEqual(again["status"], "deferred")
        edited = self.deferred.offer(write("a", x=5.0), "s")
        self.assertEqual(edited["error"], "request_id_conflict")
        self.assertEqual(len(self.deferred.pending()), 1)

    def test_capacity_and_unknown_operations_are_refused_without_holding(self):
        for rid in ("a", "b", "c"):
            self.assertEqual(self.deferred.offer(write(rid), "s")["status"], "deferred")
        full = self.deferred.offer(write("d"), "s")
        self.assertEqual(full["error"], "deferral_capacity")
        self.assertFalse(full["accepted"])
        self.assertEqual(self.deferred.offer({"op": "lidar_manual_step", "request_id": "m"}, "s")["error"],
                         "unknown_navigation_operation")
        self.assertNotIn("lidar_manual_step", WRITE_OPS)
        self.assertEqual(request_key({"goal_id": "g", "request_id": "r"}), "g")

    def test_replay_records_the_lidar_answer_and_queries_then_fall_through(self):
        self.deferred.offer(write("a"), "s1")
        entry = self.deferred.pending()[0]
        self.now = 104.0
        recorded = self.deferred.complete(entry, {"ok": True, "accepted": True, "status": "queued"})
        self.assertTrue(recorded["replayed_after_restart"])
        self.assertEqual(recorded["deferred_wait_s"], 4.0)
        self.assertEqual(recorded["original_map_session_id"], "s1")
        self.assertIsNone(self.deferred.query("a"), "the lidar owns the receipt after replay")
        self.assertEqual(self.deferred.replay_metadata("a")["original_map_session_id"], "s1")
        self.assertFalse(self.deferred.has_pending())
        self.assertEqual(self.deferred.summary()["replayed"], 1)

    def test_expiry_marks_old_writes_rejected_and_keeps_them_queryable(self):
        self.deferred.offer(write("a"), "s")
        self.now = 131.0
        self.assertEqual(self.deferred.expire(), 1)
        held = self.deferred.query("a")
        self.assertEqual((held["status"], held["error"]), ("rejected", "deferred_expired"))
        self.assertFalse(held["accepted"])
        self.assertEqual(self.deferred.summary()["expired"], 1)
        self.assertFalse(self.deferred.has_pending())

    def test_owner_cancel_drops_that_owners_writes_and_is_replayed_itself(self):
        self.deferred.offer(write("a"), "s")
        self.deferred.offer(write("b", owner="bob"), "s")
        result = self.deferred.offer({"op": "cancel_lidar_goal", "owner_id": "alice", "goal_id": "",
                                      "reason": "stop"}, "s")
        self.assertTrue(result["cancelled"] and result["deferred"])
        self.assertEqual(result["deferred_cancelled"], 1)
        self.assertEqual(self.deferred.query("a")["status"], "cancelled")
        self.assertEqual([entry["key"] for entry in self.deferred.pending()], ["b", ""])
        self.assertEqual(self.deferred.pending()[-1]["payload"]["op"], "cancel_lidar_goal")
        targeted = self.deferred.offer({"op": "cancel_lidar_goal", "owner_id": "bob", "goal_id": "b",
                                        "reason": "stop one"}, "s")
        self.assertEqual(targeted["deferred_cancelled"], 1)
        self.assertEqual(self.deferred.query("b")["reason"], "stop one")


if __name__ == "__main__":
    unittest.main()
