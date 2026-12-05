"""The ROS bridge runs on the robot's Python 3.8; its modules must stay loadable there."""
import ast
from pathlib import Path
import unittest

PACKAGE = Path(__file__).resolve().parents[1] / 'agent_harness'
# Names that exist only from Python 3.9 on.
NEWER_ATTRIBUTES = {'removeprefix', 'removesuffix', 'to_thread'}


def imported_modules(tree, modules):
    found = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            if node.level >= 1 and node.module is None:
                found |= {alias.name for alias in node.names if alias.name in modules}
            elif node.level >= 1 and node.module:
                head = node.module.split('.')[0]
                if head in modules:
                    found.add(head)
            elif node.module and node.module.startswith('agent_harness'):
                parts = node.module.split('.')
                if len(parts) > 1 and parts[1] in modules:
                    found.add(parts[1])
        elif isinstance(node, ast.Import):
            for alias in node.names:
                parts = alias.name.split('.')
                if parts[0] == 'agent_harness' and len(parts) > 1 and parts[1] in modules:
                    found.add(parts[1])
        elif (isinstance(node, ast.Call) and getattr(node.func, 'id', None) == '_sibling' and node.args
              and isinstance(node.args[0], ast.Constant) and node.args[0].value in modules):
            # navigation_manual reaches its siblings by name so that it also loads outside the package.
            found.add(node.args[0].value)
    return found


def bridge_modules():
    modules = {path.stem: path for path in PACKAGE.glob('*.py')}
    seen, pending = set(), ['ros_sensor_bridge']
    while pending:
        name = pending.pop()
        if name in seen:
            continue
        seen.add(name)
        pending += imported_modules(ast.parse(modules[name].read_text(encoding='utf-8')), modules)
    return {name: modules[name] for name in sorted(seen)}


class BridgePython38Tests(unittest.TestCase):
    def test_every_module_the_bridge_can_import_parses_as_python_38(self):
        modules = bridge_modules()
        for required in ('lightnav', 'lightnav_ros', 'ros_subscribers', 'information_archive'):
            self.assertIn(required, modules)
        for name, path in modules.items():
            with self.subTest(module=name):
                source = path.read_text(encoding='utf-8')
                tree = ast.parse(source, filename=str(path), feature_version=(3, 8))
                for node in ast.walk(tree):
                    if isinstance(node, ast.Attribute):
                        self.assertNotIn(node.attr, NEWER_ATTRIBUTES,
                                         '%s line %d uses %s, which Python 3.8 lacks' % (name, node.lineno, node.attr))
                    if isinstance(node, ast.Call) and getattr(node.func, 'id', None) == 'zip':
                        self.assertFalse([keyword for keyword in node.keywords if keyword.arg == 'strict'],
                                         '%s line %d: zip(strict=) needs Python 3.10' % (name, node.lineno))


if __name__ == '__main__':
    unittest.main()
