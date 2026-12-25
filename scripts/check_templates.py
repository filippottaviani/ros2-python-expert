"""Smoke-check every template (usage: python3 scripts/check_templates.py)."""
import importlib.util
import inspect
import os
import pathlib
import py_compile
import sys
import tempfile

from ament_index_python.packages import get_package_prefix, PackageNotFoundError
import rclpy
from rclpy.node import Node

TEMPLATES = pathlib.Path(__file__).resolve().parent.parent / 'templates'
NODE_FILES = [
    'reference_node',
    'action_server_client_node',
    'service_server_client_node',
    'async_service_client_node',
    'pointcloud_worker_node',
    'rviz_marker_publisher_node',
    'advanced_perception_recorder_node',
    'lifecycle_node',
]
# Templates incompatible with a distro, with the reason. Mirror every entry in
# references/<distro>.md; never add one without CI or upstream-source evidence behind it.
_FOXY_PY38 = (
    'Python 3.8 cannot evaluate list[str] | None in signatures; rclpy.try_shutdown is missing'
)
SKIP: dict = {
    'foxy': {
        'reference_node': _FOXY_PY38,
        'action_server_client_node': _FOXY_PY38,
        'service_server_client_node': _FOXY_PY38,
        'async_service_client_node': _FOXY_PY38,
        'pointcloud_worker_node': _FOXY_PY38,
        'rviz_marker_publisher_node': _FOXY_PY38,
        'advanced_perception_recorder_node': _FOXY_PY38 + '; rosbag2_py is not packaged',
        'lifecycle_node': 'rclpy has no lifecycle API in Foxy',
    },
}


def load(name: str):
    spec = importlib.util.spec_from_file_location(name, TEMPLATES / f'{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def node_class(module):
    return next(
        c for _, c in inspect.getmembers(module, inspect.isclass)
        if issubclass(c, Node) and c.__module__ == module.__name__
    )


def has_package(name: str) -> bool:
    try:
        get_package_prefix(name)
        return True
    except PackageNotFoundError:
        return False


def check_node(name: str) -> None:
    node = node_class(load(name))()
    try:
        if name == 'lifecycle_node':
            sequence = [
                ('trigger_configure', 'inactive'),
                ('trigger_activate', 'active'),
                ('trigger_deactivate', 'inactive'),
                ('trigger_cleanup', 'unconfigured'),
                ('trigger_configure', 'inactive'),
                ('trigger_cleanup', 'unconfigured'),
            ]
            for step, expected in sequence:
                getattr(node, step)()
                state = node._state_machine.current_state[1]
                assert state == expected, f'{step}: {state} != {expected}'
            assert node._pub is None and node._timer is None, 'cleanup leaked handles'
    finally:
        node.destroy_node()


def check_mcap_readable(bag_path: pathlib.Path) -> None:
    """Verify the closed MCAP bag can be opened and its topics read back."""
    import rosbag2_py

    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=str(bag_path.parent), storage_id='mcap')
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr',
    )
    reader.open(storage_options, converter_options)
    topics = {t.name for t in reader.get_all_topics_and_types()}
    expected = {'sensors/temperature', 'sensors/pressure'}
    assert expected.issubset(topics), f'missing topics: {expected - topics}'


def check_modular_launch() -> None:
    """Verify modular_launch builds and keeps lifecycle/namespace guardrails."""
    source = (TEMPLATES / 'modular_launch.py').read_text(encoding='utf-8')
    assert "start_state='configuring'" in source, 'missing start_state guard'
    assert "namespace=''" in source, 'LifecycleNode must pass empty namespace inside group'
    assert load('modular_launch').generate_launch_description().entities


def main() -> int:
    skip = SKIP.get(os.environ.get('ROS_DISTRO', ''), {})
    if len(sys.argv) == 3 and sys.argv[1] == '--is-skipped':
        return 0 if sys.argv[2] in skip else 1
    for name, reason in skip.items():
        print(f'SKIP {name} ({reason})')

    for path in sorted(TEMPLATES.glob('*.py')):
        if path.stem not in skip:
            py_compile.compile(str(path), doraise=True)
    print('compile: OK')

    bag_dir = tempfile.mkdtemp(prefix='check_templates_')
    record_bag = has_package('rosbag2_storage_mcap')
    rclpy.init(args=[
        '--ros-args',
        '-p', f'enable_bag_recording:={str(record_bag).lower()}',
        '-p', f'bag_output_dir:={bag_dir}',
    ])
    failures = []
    try:
        for name in NODE_FILES:
            if name in skip:
                continue
            try:
                check_node(name)
                print(f'node {name}: OK')
            except Exception as exc:
                failures.append(name)
                print(f'node {name}: FAIL {type(exc).__name__}: {exc}')
    finally:
        rclpy.try_shutdown()

    perception = 'advanced_perception_recorder_node'
    if not record_bag:
        print('mcap: not checked (rosbag2_storage_mcap not installed)')
    elif perception not in {*skip, *failures}:
        bags = list(pathlib.Path(bag_dir).glob('perception_*/*.mcap'))
        if bags:
            try:
                check_mcap_readable(bags[0])
                print(f'mcap: OK ({bags[0].name})')
            except Exception as exc:
                failures.append('mcap')
                print(f'mcap: FAIL {type(exc).__name__}: {exc}')
        else:
            failures.append('mcap')
            print(f'mcap: FAIL no .mcap written under {bag_dir}')

    if 'modular_launch' not in skip:
        try:
            check_modular_launch()
            print('launch modular_launch: OK')
        except Exception as exc:
            failures.append('modular_launch')
            print(f'launch modular_launch: FAIL {type(exc).__name__}: {exc}')

    if failures:
        print(f"FAILED: {', '.join(failures)}")
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
