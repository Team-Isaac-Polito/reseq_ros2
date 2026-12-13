#!/usr/bin/env python3
"""Regression tests for the incremental deployment change detector."""

import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import changed_packages  # noqa: E402


def write_package(src_root: Path, name: str, dependencies: list[str] | None = None) -> Path:
    package_dir = src_root / name
    package_dir.mkdir(parents=True, exist_ok=True)
    deps = ''.join(f'  <exec_depend>{dep}</exec_depend>\n' for dep in dependencies or [])
    (package_dir / 'package.xml').write_text(
        f'''<?xml version="1.0"?>
<package format="3">
  <name>{name}</name>
  <version>0.0.0</version>
  <description>Test package</description>
  <maintainer email="test@example.com">Test</maintainer>
  <license>Apache-2.0</license>
{deps}</package>
''',
        encoding='utf-8',
    )
    source_dir = package_dir / 'src'
    source_dir.mkdir(exist_ok=True)
    (source_dir / 'node.py').write_text('print("hello")\n', encoding='utf-8')
    return package_dir


class ManifestDiffTests(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.src = self.root / 'src'
        self.src.mkdir()
        write_package(self.src, 'alpha')
        write_package(self.src, 'beta')
        self.manifest = self.root / 'build' / '.build_manifest.json'
        self.manifest.parent.mkdir()
        self.manifest.write_text(
            json.dumps(changed_packages.scan_workspace(self.src)),
            encoding='utf-8',
        )

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def test_deleted_package_requires_full_rebuild(self) -> None:
        import shutil

        shutil.rmtree(self.src / 'beta')
        diff = changed_packages.diff_manifest(self.manifest, self.src)
        self.assertEqual(diff['removed_pkgs'], ['beta'])
        self.assertTrue(diff['full_rebuild_needed'])
        self.assertTrue(diff['deps_changed'])

    def test_deleted_file_marks_owning_package(self) -> None:
        (self.src / 'alpha' / 'src' / 'node.py').unlink()
        diff = changed_packages.diff_manifest(self.manifest, self.src)
        self.assertIn('alpha', diff['changed_pkgs'])
        self.assertNotIn('beta', diff['changed_pkgs'])
        self.assertFalse(diff['full_rebuild_needed'])

    def test_renamed_file_marks_owning_package(self) -> None:
        old = self.src / 'beta' / 'src' / 'node.py'
        new = self.src / 'beta' / 'src' / 'renamed_node.py'
        old.rename(new)
        diff = changed_packages.diff_manifest(self.manifest, self.src)
        self.assertIn('beta', diff['changed_pkgs'])
        self.assertNotIn('alpha', diff['changed_pkgs'])

    def test_new_dependency_flags_rosdep_check(self) -> None:
        write_package(self.src, 'alpha', dependencies=['some_new_system_dependency'])
        diff = changed_packages.diff_manifest(self.manifest, self.src)
        self.assertIn('alpha', diff['changed_pkgs'])
        self.assertTrue(diff['deps_changed'])

    def test_new_package_is_detected(self) -> None:
        write_package(self.src, 'gamma')
        diff = changed_packages.diff_manifest(self.manifest, self.src)
        self.assertIn('gamma', diff['changed_pkgs'])
        self.assertTrue(diff['deps_changed'])

    def test_removed_package_manifest_detects_submodule_changes(self) -> None:
        removed_manifest = self.root / 'packages-before.json'
        removed_manifest.write_text(json.dumps(['alpha', 'beta', 'retired']), encoding='utf-8')
        diff = changed_packages.from_git_diff(
            self.src,
            ['M\talpha/src/node.py'],
            removed_manifest=removed_manifest,
        )
        self.assertEqual(diff['removed_pkgs'], ['retired'])
        self.assertTrue(diff['full_rebuild_needed'])
        self.assertIn('alpha', diff['changed_pkgs'])


class ArtifactCleanupTests(unittest.TestCase):
    def test_removed_package_artifacts_are_deleted(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            workspace = Path(tmp)
            for artifact_root in ('build', 'install'):
                (workspace / artifact_root / 'removed_pkg').mkdir(parents=True)
                (workspace / artifact_root / 'kept_pkg').mkdir(parents=True)
                (workspace / artifact_root / 'removed_pkg' / 'artifact').write_text('x')

            removed = changed_packages.clean_artifacts(workspace, ['removed_pkg'])

            self.assertEqual(len(removed), 2)
            self.assertFalse((workspace / 'build' / 'removed_pkg').exists())
            self.assertFalse((workspace / 'install' / 'removed_pkg').exists())
            self.assertTrue((workspace / 'build' / 'kept_pkg').exists())
            self.assertTrue((workspace / 'install' / 'kept_pkg').exists())

    def test_invalid_package_name_is_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):
                changed_packages.clean_artifacts(Path(tmp), ['../escape'])


if __name__ == '__main__':
    unittest.main()
