import argparse
import ast
import copy
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


SOURCE = Path(__file__).with_name("stream_depth_history.py")


def wait_for_depth(queue, clock):
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    capture = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "capture")
    loop = next(node for node in ast.walk(capture) if isinstance(node, ast.While)
                and "shutdown_event" in ast.dump(node.test))
    loop = copy.deepcopy(loop)
    stop = next(i for i, node in enumerate(loop.body) if isinstance(node, ast.Assign)
                and any(isinstance(target, ast.Name) and target.id == "last_depth" for target in node.targets))
    loop.body = loop.body[:stop + 1] + [ast.Return(value=ast.Name(id="depth_frame", ctx=ast.Load()))]
    function = ast.parse("def wait():\n    running = True\n    last_depth = 0\n").body[0]
    function.body.append(loop)
    module = ast.fix_missing_locations(ast.Module(body=[function], type_ignores=[]))
    namespace = {"depth_queue": queue, "time": clock,
                 "recording_server": SimpleNamespace(shutdown_event=SimpleNamespace(is_set=lambda: False)),
                 "rs": SimpleNamespace(timestamp_domain=SimpleNamespace(global_time="global"))}
    exec(compile(module, str(SOURCE), "exec"), namespace)
    return namespace["wait"]()


class CaptureRecoveryTests(unittest.TestCase):
    def test_short_drop_does_not_terminate_capture(self):
        frame = Mock()
        frame.as_depth_frame.return_value = frame
        frame.get_frame_timestamp_domain.return_value = "global"
        queue = SimpleNamespace(try_wait_for_frame=Mock(side_effect=[(False, None), (True, frame)]))
        self.assertIs(wait_for_depth(queue, SimpleNamespace(monotonic=Mock(side_effect=[1.1, 1.2]))), frame)
        self.assertEqual(queue.try_wait_for_frame.call_count, 2)

    def test_continuous_depth_loss_is_still_an_explicit_error(self):
        queue = SimpleNamespace(try_wait_for_frame=Mock(return_value=(False, None)))
        with self.assertRaisesRegex(RuntimeError, "more than 5 seconds"):
            wait_for_depth(queue, SimpleNamespace(monotonic=lambda: 5.1))

    def test_default_and_recovery_frame_ids(self):
        tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
        tree.body = [node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "parse_args"]
        namespace = {"argparse": argparse, "Path": Path}
        exec(compile(tree, str(SOURCE), "exec"), namespace)
        for args, expected in [([], 0), (["--frame-id-start", "1793459000000"], 1793459000000)]:
            with patch.object(sys, "argv", [str(SOURCE)] + args):
                self.assertEqual(namespace["parse_args"]().frame_id_start, expected)


if __name__ == "__main__":
    unittest.main()
