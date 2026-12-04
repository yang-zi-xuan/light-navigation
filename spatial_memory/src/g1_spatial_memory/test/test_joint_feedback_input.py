"""Exercise joint source admission and timestamp ownership at the BodyState boundary."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from g1_body_model import BodyState
from joint_feedback_input import JointInput, JointSample, input_topics


HIGH, LOW = input_topics("auto")


def observation(topic, tick, at, code=1, gid=None, generation=1, mode=0, q=0.):
    sample = JointSample()
    sample.steady, sample.wall, sample.source = at, 10000 + at, 9000 + at
    sample.tick, sample.mode, sample.machine = tick, mode, 5
    sample.gid = gid or (b'aa' if topic == HIGH else b'bb')
    sample.generation = generation
    sample.angles[:] = [q]*29
    return topic, code, sample


class JointFeedbackTests(unittest.TestCase):
    def setUp(self):
        self.body = BodyState(None, 350, 350, 100)
        self.inputs = JointInput(self.body)

    def test_explicit_name_is_single_source(self):
        for name in (HIGH, LOW, "custom/joints"):
            self.assertEqual(input_topics(name), (name,))
        for bad in ("", None, " "):
            with self.assertRaises(ValueError):
                input_topics(bad)

    def test_high_frequency_has_priority_and_uses_native_receipt(self):
        self.inputs.update([observation(HIGH, 100, 10), observation(LOW, 101, 11)])
        self.assertEqual(self.body.samples[-1][:3], (10010, 10, 100))
        fields = self.inputs.provenance()
        self.assertEqual(fields['joint_topic'], HIGH)
        self.assertEqual(fields['joint_writer_gid'], 'aa')
        self.assertEqual(fields['last_input_dds_source_ns'], '9010')

    def test_repeated_tick_never_refreshes_across_topics_or_polls(self):
        self.inputs.update([observation(HIGH, 123, 10)])
        self.inputs.update([observation(HIGH, 123, 15), observation(LOW, 123, 12)])
        self.inputs.update([observation(HIGH, 123, 15, code=0), observation(LOW, 123, 375)])
        self.assertEqual(len(self.body.samples), 1)
        self.assertEqual(self.body.samples[-1][:3], (10010, 10, 123))
        self.assertEqual(self.inputs.provenance()['joint_topic'], HIGH)

    def test_fallback_and_recovery_clear_incompatible_history(self):
        self.inputs.update([observation(HIGH, 12, 10), observation(LOW, 10, 9)])
        first = self.body.epoch
        self.inputs.update([observation(HIGH, 12, 10, code=0), observation(LOW, 380, 380)])
        self.assertEqual(self.body.epoch, first+1)
        self.assertEqual(list(s[2] for s in self.body.samples), [380])
        self.inputs.update([observation(HIGH, 379, 381), observation(LOW, 381, 382)])
        self.assertEqual(self.body.epoch, first+1)
        self.assertEqual(self.inputs.provenance()['joint_topic'], LOW)
        self.inputs.update([observation(HIGH, 385, 385), observation(LOW, 381, 382)])
        self.assertEqual(self.body.epoch, first+2)
        self.assertEqual([s[2] for s in self.body.samples], [385])

    def test_source_reboot_or_wrap(self):
        self.inputs.update([observation(LOW, 2**32-2, 10)])
        self.inputs.update([observation(HIGH, 1, 11)])
        self.assertEqual(self.inputs.provenance()['joint_topic'], HIGH)
        self.inputs.update([observation(LOW, 3, 12, generation=2)])
        self.inputs.update([observation(HIGH, 1, 400, generation=3)])
        self.assertEqual(self.body.samples[-1][2], 1)
        self.assertEqual(len(self.body.samples), 1)

    def test_quarantine_cannot_restore_the_same_cached_tick(self):
        self.inputs.update([observation(HIGH, 20, 10)])
        self.inputs.update([observation(HIGH, 20, 10, code=2)])
        self.inputs.update([observation(LOW, 20, 380)])
        self.assertFalse(self.body.samples)
        self.inputs.update([observation(HIGH, 20, 10)])
        self.assertFalse(self.body.samples)
        self.inputs.update([observation(HIGH, 421, 411)])
        self.assertEqual(self.body.samples[-1][2], 421)

    def test_same_topic_new_writer_or_counter_run_starts_new_epoch(self):
        self.inputs.update([observation(HIGH, 200, 100)])
        epoch = self.body.epoch
        self.inputs.update([observation(HIGH, 300, 200, gid=b'cc', generation=2)])
        self.assertEqual(self.body.epoch, epoch+1)
        self.assertEqual(len(self.body.samples), 1)
        self.inputs.update([observation(HIGH, 10, 210, gid=b'cc', generation=3, code=4)])
        self.assertFalse(self.body.samples)
        self.inputs.update([observation(HIGH, 11, 211, gid=b'cc', generation=3)])
        self.assertEqual([s[2] for s in self.body.samples], [11])

    def test_conflicting_writer_quarantines_one_topic(self):
        self.inputs.update([observation(HIGH, 10, 10)])
        self.inputs.update([observation(HIGH, 11, 11, code=2), observation(LOW, 12, 12)])
        self.assertEqual(self.inputs.provenance()['joint_topic'], LOW)
        self.inputs.update([observation(HIGH, 13, 13, code=2), observation(LOW, 13, 13, code=2)])
        self.assertFalse(self.body.samples)
        self.assertEqual(self.body.issue, 'multiple_joint_sources')
        epoch = self.body.epoch
        self.inputs.update([observation(HIGH, 14, 14, code=2)])
        self.assertEqual(self.body.epoch, epoch)

    def test_unsupported_missing_and_invalid_input(self):
        for obs, status in [(observation(HIGH, 15, 15, code=3), 'joint_source_identity_unavailable'),
                            (observation(HIGH, 15, 15, mode=1), 'unsupported_joint_mode'),
                            (observation(HIGH, 15, 15, q=math.nan), 'invalid_joints')]:
            self.inputs.update([observation(HIGH, 14, 14)])
            self.inputs.update([obs])
            self.assertEqual(self.body.issue, status)
            self.assertFalse(self.body.samples)

    def test_unqualified_writer_and_absent_inputs(self):
        self.inputs.update([observation(HIGH, 1, 1, code=4), observation(LOW, 1, 1, code=0)])
        self.assertFalse(self.body.samples)
        self.inputs.update([observation(HIGH, 2, 2)])
        original = self.body.samples[-1]
        self.inputs.update([observation(HIGH, 2, 2, code=0), observation(LOW, 1, 1, code=0)])
        self.assertEqual(self.body.samples[-1], original)
        with self.assertRaises(ValueError):
            self.inputs.update([observation(HIGH, 2, 3, code=99)])


if __name__ == '__main__':
    unittest.main()
