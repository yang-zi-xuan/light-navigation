"""Read joint samples taken by the in-process Foxy subscriber and select a single measured stream."""
import ctypes as C
import math
from pathlib import Path


def input_topics(setting):
    if setting == 'auto':
        return ('/lowstate', '/lf/lowstate')
    if not isinstance(setting, str) or not setting.strip():
        raise ValueError('joint_topic must be auto or a ROS topic name')
    return (setting,)


class JointSample(C.Structure):
    _fields_ = [('steady', C.c_int64), ('wall', C.c_int64), ('source', C.c_int64),
                ('generation', C.c_uint64), ('tick', C.c_uint32), ('mode', C.c_uint8),
                ('machine', C.c_uint8), ('gid', C.c_char * 49), ('angles', C.c_float * 29),
                ('writers', C.c_uint32), ('matches', C.c_uint32), ('advances', C.c_uint32),
                ('reference_gid', C.c_char * 49)]


class NativeJointReader:
    def __init__(self, topics, freshness_ns, library):
        self.topics = topics
        api = self.api = C.CDLL(str(Path(library)))
        api.g1_sample_size.restype = C.c_size_t
        api.g1_reader_error.restype = C.c_char_p
        if C.sizeof(JointSample) != api.g1_sample_size():
            raise RuntimeError('joint reader ABI mismatch')
        api.g1_reader_open.argtypes = [C.c_char_p, C.c_char_p, C.c_int64]
        api.g1_reader_open.restype = C.c_void_p
        api.g1_reader_latest.argtypes = [C.c_void_p, C.c_uint, C.POINTER(JointSample)]
        api.g1_reader_latest.restype = C.c_int
        api.g1_reader_close.argtypes = [C.c_void_p]
        api.g1_reader_close.restype = None
        fallback = topics[1].encode() if len(topics) == 2 else None
        self.handle = api.g1_reader_open(topics[0].encode(), fallback, freshness_ns)
        if not self.handle:
            raise RuntimeError(api.g1_reader_error().decode())

    def read(self):
        rows = []
        for index, topic in enumerate(self.topics):
            sample = JointSample()
            code = self.api.g1_reader_latest(self.handle, index, C.byref(sample))
            if code < 0:
                raise RuntimeError(self.api.g1_reader_error().decode())
            rows.append((topic, code, sample))
        return rows

    def close(self):
        if self.handle:
            self.api.g1_reader_close(self.handle)
            self.handle = None


class JointInput:
    """Order is priority. All samples in BodyState history belong to one topic, writer and counter run."""
    def __init__(self, state):
        self.state = state
        self.identity = None
        self.previous_identity = None
        self.last_tick = None
        self.last_received = None
        self.last_source_ns = None
        self.status = {}
        self.proof = None

    def update(self, inputs):
        chosen = None
        blocked = None
        self.status = {}
        for topic, code, sample in inputs:
            if code not in (0, 1, 2, 3, 4, 5):
                raise ValueError('Unknown native joint reader status')
            problem = {0:'no_advancing_sample', 2:'multiple_joint_sources',
                       3:'joint_source_identity_unavailable', 4:'waiting_for_advancing_tick',
                       5:'joint_crosscheck_failed'}.get(code)
            if code in (1, 4):
                if sample.mode != 0:
                    problem = 'unsupported_joint_mode'
                elif not all(math.isfinite(v) for v in sample.angles):
                    problem = 'invalid_joints'
                elif self.previous_identity is not None and topic != self.previous_identity[0]:
                    # A slower copy of the preceding hardware sample on another topic
                    # cannot refresh its receipt. After a full outage, a counter reset
                    # is accepted in a new source epoch once that writer advances.
                    delta = (sample.tick - self.last_tick) % 2**32
                    elapsed = sample.steady - self.last_received
                    if elapsed <= 0 or delta == 0 or (delta >= 2**31 and elapsed <= self.state.joint_age):
                        problem = 'older_or_duplicate_sample'
            self.status[topic] = problem or 'available'
            if problem is None:
                if chosen is None:
                    chosen = (topic, sample)
            elif problem not in ('no_advancing_sample', 'waiting_for_advancing_tick', 'older_or_duplicate_sample'):
                if self.identity is None or topic == self.identity[0]:
                    blocked = problem
            elif code == 4 and self.identity is not None and topic == self.identity[0]:
                identity = (topic, sample.gid.decode(), sample.generation)
                if identity != self.identity:
                    blocked = 'waiting_for_advancing_tick'
        if chosen is None:
            if blocked and (self.identity is not None or self.state.issue != blocked):
                self.state.reset(blocked)
                self.identity = None
            return

        topic, sample = chosen
        identity = (topic, sample.gid.decode(), sample.generation)
        self.proof = dict(active_writers=sample.writers, matched_low_ticks=sample.matches,
                          advancing_samples_in_recent_buckets=sample.advances,
                          low_reference_gid=sample.reference_gid.decode() or None)
        if identity == self.previous_identity and self.last_tick == sample.tick:
            return
        if self.identity is not None and identity != self.identity:
            self.state.reset('joint_source_changed')
        self.identity = identity
        self.previous_identity = identity
        self.last_tick = sample.tick
        self.last_received = sample.steady
        self.last_source_ns = sample.source or None
        self.state.joints(sample.wall, sample.steady, sample.tick, sample.mode,
                          sample.machine, list(sample.angles))

    def provenance(self):
        return dict(joint_topic=self.identity[0] if self.identity else None,
                    joint_writer_gid=self.identity[1] if self.identity else None,
                    joint_selection=self.proof if self.identity else None,
                    joint_inputs=dict(self.status), last_input_tick=self.last_tick,
                    last_input_dds_source_ns=str(self.last_source_ns) if self.last_source_ns is not None else None)
