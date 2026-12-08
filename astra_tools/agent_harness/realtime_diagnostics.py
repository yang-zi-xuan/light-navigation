"""Local monotonic timestamps for the duplex speech path; no media payloads."""

from __future__ import annotations

from dataclasses import dataclass, field


def _ms(duration_ns):
    return round(duration_ns / 1_000_000, 2)


@dataclass
class SpeechTurn:
    sequence: int
    item_id: str | None = None
    events: dict = field(default_factory=dict)

    def fields(self, now_ns):
        fields = {"monotonic_ns": now_ns, "turn_seq": self.sequence or None,
                  "utterance_id": self.item_id}
        for stage, name in (("started", "asr_started"), ("committed", "input_commit"),
                            ("completed", "asr_completed")):
            stamp = self.events.get(stage)
            if stamp is not None and stamp <= now_ns:
                fields["since_" + name + "_ms"] = _ms(now_ns - stamp)
        return fields


@dataclass
class ResponseTiming:
    turn: SpeechTurn
    created_ns: int
    first_audio_ns: int | None = None
    speaker_reported: bool = False

    def fields(self, now_ns):
        fields = self.turn.fields(now_ns)
        fields["since_response_created_ms"] = _ms(now_ns - self.created_ns)
        if self.first_audio_ns is not None and self.first_audio_ns <= now_ns:
            fields["since_first_audio_ms"] = _ms(now_ns - self.first_audio_ns)
        # Keep the existing elapsed_ms metric with an explicit local anchor.
        for anchor in ("asr_completed", "input_commit"):
            key = "since_" + anchor + "_ms"
            if key in fields:
                fields.update(elapsed_ms=fields[key], elapsed_anchor=anchor)
                break
        return fields


class AudioUploadWindow:
    """Aggregate application queue and socket-write waits without logging each 20 ms packet."""

    WINDOW_NS = 10_000_000_000
    PACKET_NS = 20_000_000
    MIC_COUNTERS = ("mic_packets", "mic_underruns", "mic_dropped", "client_mic_dropped")

    def __init__(self, start_ns, mic):
        self.start_ns = start_ns
        self.mic_baseline = {key: mic.get(key, 0) for key in self.MIC_COUNTERS}
        self.packets = self.over_packet_time = self.waited_on_video = 0
        self.queue_max_ns = self.write_max_ns = 0

    def record(self, queued_ns, write_ns, end_ns, last_video_end_ns):
        self.packets += 1
        queue_ns = write_ns - queued_ns
        self.queue_max_ns = max(self.queue_max_ns, queue_ns)
        self.write_max_ns = max(self.write_max_ns, end_ns - write_ns)
        if end_ns - queued_ns >= self.PACKET_NS:
            self.over_packet_time += 1
        if queue_ns >= self.PACKET_NS and last_video_end_ns > queued_ns:
            self.waited_on_video += 1

    def fields(self, end_ns, mic):
        return {
            "start_monotonic_ns": self.start_ns, "end_monotonic_ns": end_ns,
            "sent_packets": self.packets, "max_writer_queue_wait_ms": _ms(self.queue_max_ns),
            "max_socket_send_ms": _ms(self.write_max_ns), "send_over_20ms": self.over_packet_time,
            "queue_over_20ms_with_video_write": self.waited_on_video,
            **{key: mic.get(key, 0) - self.mic_baseline[key] for key in self.MIC_COUNTERS},
        }
