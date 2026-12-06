"""HD/ordinary channels share one original frame and never use image buffers."""
import json
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

pytest.importorskip("rclpy")
from builtin_interfaces.msg import Time
from sensor_msgs.msg import Image
from rclpy.serialization import serialize_message, deserialize_message
from sensor_hub.config import load_yaml, validate_config, buffered_streams
from sensor_hub.phone_camera_node import PhoneCameraNode
from sensor_hub import record_cli
from sensor_hub.recording import select_topics

ROOT = Path(__file__).resolve().parents[1]


def publisher_node(standard=True):
    ordinary, hd, ordinary_info, hd_info = [], [], [], []
    node = SimpleNamespace(
        width=640, height=360, hd_width=1280, hd_height=720,
        reader_width=1280, reader_height=720, hd_enabled=True, standard_enabled=standard,
        frame_id="phone", _state_lock=threading.Lock(), _published_count=0, _hd_published_count=0,
        image_pub=SimpleNamespace(publish=ordinary.append), hd_image_pub=SimpleNamespace(publish=hd.append),
        info_pub=SimpleNamespace(publish=ordinary_info.append), hd_info_pub=SimpleNamespace(publish=hd_info.append),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=123, nanosec=456))),
    )
    return node, ordinary, hd, ordinary_info, hd_info


def test_original_hd_pixels_and_downsampled_pixels_have_the_same_stamp():
    node, ordinary, hd, ordinary_info, hd_info = publisher_node()
    now=time.time_ns()
    sample=now-90000000
    node._frame_timing={"capture_unix_ns":sample, "state":"mapped"}
    node.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(
        to_msg=lambda:Time(sec=now//1000000000,nanosec=now%1000000000)))
    frame = np.arange(1280*720*3, dtype=np.uint8).reshape((720,1280,3))
    expected_hd = frame.tobytes()
    expected_ordinary = cv2.resize(frame, (640,360), interpolation=cv2.INTER_AREA).tobytes()
    PhoneCameraNode._publish_frame(node, frame)
    frame.fill(0)
    small = deserialize_message(serialize_message(ordinary[0]), Image)
    large = deserialize_message(serialize_message(hd[0]), Image)
    assert (small.width,small.height,small.step)==(640,360,1920)
    assert (large.width,large.height,large.step)==(1280,720,3840)
    assert bytes(large.data)==expected_hd and bytes(small.data)==expected_ordinary
    assert small.header.stamp==large.header.stamp==ordinary_info[0].header.stamp==hd_info[0].header.stamp
    assert small.header.stamp.sec*1000000000+small.header.stamp.nanosec==sample
    assert (hd_info[0].width,hd_info[0].height)==(1280,720)
    assert node._published_count==node._hd_published_count==1


def test_small_frame_is_never_upscaled_to_fake_hd():
    node, ordinary, hd, _, _ = publisher_node()
    with pytest.raises(ValueError,match="unexpected shape"):
        PhoneCameraNode._publish_frame(node,np.zeros((360,640,3),dtype=np.uint8))
    assert not ordinary and not hd


def test_hd_only_mode_does_not_publish_an_ordinary_image():
    node, ordinary, hd, _, _ = publisher_node(standard=False)
    PhoneCameraNode._publish_frame(node,np.zeros((720,1280,3),dtype=np.uint8))
    assert not ordinary and len(hd)==1
    assert node._published_count==0 and node._hd_published_count==1


def test_both_channels_use_one_capture_instance_at_hd_read_size():
    node, _, _, _, _ = publisher_node()
    starts, frames, closed = [], [], []
    node._stop=threading.Event();node._camera_lock=threading.Lock();node._camera=None
    node.serial,node.facing,node.camera_id='fake','back',None
    node.capture_width,node.capture_height,node.fps,node.read_fps=1280,720,30,1
    node.startup_timeout,node.frame_timeout,node.reconnect_seconds=15.,5.,0.
    node._publish_frame=lambda frame:frames.append(frame.shape)
    node.get_logger=lambda:SimpleNamespace(warning=lambda _:pytest.fail('unexpected capture error'))
    class Camera:
        def __init__(self,**kwargs):starts.append(kwargs)
        def start(self):pass
        def frames(self):
            yield np.zeros((720,1280,3),dtype=np.uint8)
            node._stop.set()
        def close(self):closed.append(True)
    node._load_camera_class=lambda:Camera
    PhoneCameraNode._capture_loop(node)
    assert len(starts)==1 and closed==[True] and frames==[(720,1280,3)]
    assert starts[0]['width']==1280 and starts[0]['height']==720 and starts[0]['read_fps']==1


@pytest.mark.parametrize('fault',['upscaled','smaller_than_standard','buffered'])
def test_invalid_hd_policy_fails_before_capture(fault):
    config=load_yaml(ROOT/'config/sensors_codex.yaml')
    if fault=='upscaled':config['phone_camera']['capture_width']=640
    elif fault=='smaller_than_standard':config['phone_camera']['hd_width']=320
    else:config['streams']['phone_image_hd']['buffer']['enabled']=True
    with pytest.raises(ValueError):validate_config(config)


def test_hd_record_selection_is_independent_and_shared_status_is_deduplicated():
    selected,topics=select_topics(['phone_image_hd'])
    assert selected==['phone_image_hd']
    assert set(topics)=={'/sensors/phone/image_hd_raw','/sensors/phone/camera_info_hd','/sensors/phone/status'}
    _,topics=select_topics(['phone_image','phone_image_hd'])
    assert topics.count('/sensors/phone/status')==1 and '/sensors/phone/image_raw' in topics
    assert set(buffered_streams(load_yaml(ROOT/'config/sensors_codex.yaml')))=={'phone_gps','pocket3_state'}


def test_hd_has_a_standalone_record_entry(monkeypatch):
    calls=[]
    monkeypatch.setattr(record_cli,'main',lambda args:calls.append(args) or 0)
    assert record_cli.record_phone_image_hd(['--seconds','10'])==0
    assert calls==[['--streams','phone_image_hd','--seconds','10']]
