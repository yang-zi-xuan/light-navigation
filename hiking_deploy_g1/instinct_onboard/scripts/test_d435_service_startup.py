"""Exercise the real streamer entry point without opening sensors or controllers."""
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock


SCRIPT = Path(__file__).with_name("stream_depth_history.py")


def entry(run):
    tree = ast.parse(SCRIPT.read_text(encoding="utf-8"))
    tree.body = [node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "main"]
    capture = Mock()
    namespace = {"subprocess": SimpleNamespace(run=run, PIPE=-1, STDOUT=-2, DEVNULL=-3),
                 "time": SimpleNamespace(monotonic=Mock(return_value=1), sleep=Mock()),
                 "parse_args": Mock(return_value="test-config"), "capture": capture}
    exec(compile(tree, str(SCRIPT), "exec"), namespace)
    return namespace["main"], capture


def state(code, status, enable=1):
    return SimpleNamespace(returncode=code, stdout=(
        "get service state success. name:video_hub_pc4, starttime:1, status:%d, enable:%d\n" % (status, enable)))


class ServiceStartupTests(unittest.TestCase):
    def test_stopped_service_with_exit_one_still_starts_capture(self):
        run = Mock(return_value=state(1, 1))
        main, capture = entry(run)
        main()
        capture.assert_called_once_with("test-config")
        self.assertEqual(run.call_count, 1)

    def test_running_service_is_stopped_and_restored(self):
        run = Mock(side_effect=[state(0, 0), SimpleNamespace(returncode=1),
                                SimpleNamespace(returncode=1), SimpleNamespace(returncode=1),
                                SimpleNamespace(returncode=0)])
        main, capture = entry(run)
        main()
        capture.assert_called_once()
        operations = [call.args[0] for call in run.call_args_list]
        self.assertEqual(operations[1], ["/unitree/sbin/mscli", "stopservice", "video_hub_pc4"])
        self.assertEqual(operations[3], ["/unitree/sbin/mscli", "startservice", "video_hub_pc4"])

    def test_a_running_service_is_handled_even_when_autostart_is_disabled(self):
        run = Mock(side_effect=[state(0, 0, enable=0), SimpleNamespace(returncode=0),
                                SimpleNamespace(returncode=1), SimpleNamespace(returncode=0),
                                SimpleNamespace(returncode=0)])
        main, capture = entry(run)
        main()
        capture.assert_called_once()
        self.assertEqual(run.call_count, 5)

    def test_actual_query_errors_are_not_mistaken_for_a_stopped_service(self):
        for query in [SimpleNamespace(returncode=1, stdout="get service state failed"),
                      SimpleNamespace(returncode=2, stdout=state(1, 1).stdout),
                      SimpleNamespace(returncode=1, stdout=state(1, 1).stdout.replace("status:1", "status:9")),
                      SimpleNamespace(returncode=1, stdout=state(1, 1).stdout.replace("name:video_hub_pc4,", "name:other,"))]:
            with self.subTest(query=query):
                run = Mock(return_value=query)
                main, capture = entry(run)
                with self.assertRaisesRegex(RuntimeError, "Failed to query video_hub_pc4"):
                    main()
                capture.assert_not_called()
                self.assertEqual(run.call_count, 1)

    def test_capture_failure_still_restores_the_previously_running_service(self):
        run = Mock(side_effect=[state(0, 0), SimpleNamespace(returncode=0),
                                SimpleNamespace(returncode=1), SimpleNamespace(returncode=0),
                                SimpleNamespace(returncode=0)])
        main, capture = entry(run)
        capture.side_effect = RuntimeError("test capture failure")
        with self.assertRaisesRegex(RuntimeError, "test capture failure"):
            main()
        self.assertEqual(run.call_args_list[3].args[0], ["/unitree/sbin/mscli", "startservice", "video_hub_pc4"])


if __name__ == "__main__":
    unittest.main()
