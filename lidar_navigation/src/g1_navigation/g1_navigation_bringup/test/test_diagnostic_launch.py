"""Exercise the real global process-exit callback with harmless Foxy subprocesses."""
import importlib.util
from pathlib import Path
import sys
import time
from launch import LaunchDescription, LaunchService
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


path = Path(__file__).resolve().parents[1] / 'launch/navigation.launch.py'
spec = importlib.util.spec_from_file_location('navigation_launch_under_test', path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
events = []
start = time.monotonic()


def exited(event, context):
    actions = module._critical_process_exited(event, context)
    events.append((event.action.node_name, len(actions), time.monotonic() - start))
    return actions


passive = Node(executable=sys.executable, name='navigation_diagnostics',
               arguments=['-c', 'import time; time.sleep(0.3)'])
critical = Node(executable=sys.executable, name='diagnostic_launch_test_critical',
                arguments=['-c', 'import time; time.sleep(1.2)'])
service = LaunchService()
service.include_launch_description(LaunchDescription([
    RegisterEventHandler(OnProcessExit(on_exit=exited)), passive, critical]))
assert service.run() == 0
assert len(events) == 2, events
assert events[0][0].rsplit('/', 1)[-1] == 'navigation_diagnostics', events
assert events[0][1] == 0, events
assert events[1][0].rsplit('/', 1)[-1] == 'diagnostic_launch_test_critical', events
assert events[1][1] == 1, events
assert events[1][2] > events[0][2] + 0.5, events
print('PASS passive exit ignored; critical exit emits Shutdown:', events)
