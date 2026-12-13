# reseq_ros2 tests

How to run the tests of the whole workspace is described in the
[root README](../../README.md#testing). This file covers how this package's suite is organised.

Tests are grouped by directory. Every test is marked with the name of its directory
(see `conftest.py`), so a single category can be selected with `-m`.

| Directory      | Marker        | What it covers                                                     |
| -------------- | ------------- | ------------------------------------------------------------------ |
| `unit/`        | `unit`        | Node logic driven directly, publishers/clients replaced by doubles |
| `integration/` | `integration` | A real node over the ROS graph (`launch_testing`), fake services   |
| `launch/`      | `launch`      | Full launch files, e.g. `/remote` → wheel commands end to end      |
| `simulation/`  | `simulation`  | Headless Gazebo tests (none yet)                                   |
| `test_*.py`    | `linter`      | Static checks (xmllint), marked in the file itself                 |

A new test file in one of the directories above gets its marker automatically.

Shared test doubles and input builders (`RecordingPublisher`, `remote()`, `buttons()`,
`spin_until()`, ...) live in `helpers.py`.

## Running a single file

For a quicker loop, run pytest from this package's directory after sourcing the
workspace, e.g. `python3 -m pytest test/unit/test_scaler.py`. A launch test can also be
run on its own with `PYTHONPATH=test launch_test test/launch/test_core_launch.py`, which
prints every test case.

## Reading launch test failures

For `launch_testing` files, pytest reports one item per file: the failing case and the
output of the launched nodes are in `build/reseq_ros2/pytest.xml` and in
`log/latest_test/reseq_ros2/stdout_stderr.log`.
