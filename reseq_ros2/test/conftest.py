"""Shared pytest configuration for the reseq_ros2 test suite.

Every test is marked with the category of the directory it lives in, so a single
category can be run with ``-m <category>``:

    test/unit/         -> unit         pure logic, nodes driven directly, no ROS graph
    test/integration/  -> integration  real nodes talking over ROS topics/services
    test/launch/       -> launch       full launch files started with launch_testing
    test/*.py          -> linter       static checks (xmllint)
"""

from pathlib import Path

import pytest
import rclpy

_CATEGORIES = ('unit', 'integration', 'launch', 'simulation')


def pytest_collection_modifyitems(config, items):
    test_root = Path(__file__).parent
    for item in items:
        try:
            parts = Path(str(item.fspath)).relative_to(test_root).parts
        except ValueError:
            continue
        if len(parts) > 1 and parts[0] in _CATEGORIES:
            item.add_marker(getattr(pytest.mark, parts[0]))


@pytest.fixture(scope='module')
def ros_args() -> list[str]:
    """ROS arguments used to initialise rclpy, override it in a test module if needed."""
    return []


@pytest.fixture(scope='module')
def ros_context(ros_args):
    """Initialise rclpy once per test module."""
    rclpy.init(args=['--ros-args', *ros_args])
    yield
    rclpy.shutdown()
