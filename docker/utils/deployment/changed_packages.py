#!/usr/bin/env python3
"""Detect ROS 2 packages affected by source, file, package, or dependency changes."""

import argparse
import hashlib
import json
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

IGNORED_DIRS = {'.git', '__pycache__', '.vscode', 'build', 'install', 'log'}
DEPENDENCY_TAGS = {
    'depend',
    'build_depend',
    'build_export_depend',
    'buildtool_depend',
    'buildtool_export_depend',
    'exec_depend',
    'test_depend',
}


def _parse_package_xml(package_xml: Path) -> tuple[str | None, list[str], str]:
    """Return (package_name, sorted_dependencies, sha256_hex) for a package.xml."""
    raw = package_xml.read_bytes()
    sha256 = hashlib.sha256(raw).hexdigest()
    try:
        root = ET.fromstring(raw)
    except ET.ParseError:
        return None, [], sha256

    name_el = root.find('name')
    name = name_el.text.strip() if name_el is not None and name_el.text else None
    deps = sorted(
        f'{el.tag}:{el.text.strip()}'
        for el in root
        if el.tag in DEPENDENCY_TAGS and el.text and el.text.strip()
    )
    return name, deps, sha256


def _find_owning_package(path: Path, src_root: Path) -> str | None:
    """Walk upward from path to src_root looking for package.xml."""
    current = path if path.is_dir() else path.parent
    src_resolved = src_root.resolve()
    while True:
        pkg_xml = current / 'package.xml'
        if pkg_xml.is_file():
            name, _, _ = _parse_package_xml(pkg_xml)
            return name
        if current.resolve() == src_resolved or current == current.parent:
            return None
        current = current.parent


def _find_packages_under(directory: Path) -> set[str]:
    """Find all ROS 2 packages inside a directory (e.g. a submodule)."""
    packages: set[str] = set()
    for root, dirs, files in os.walk(directory):
        dirs[:] = [d for d in dirs if d not in IGNORED_DIRS]
        if 'package.xml' in files:
            name, _, _ = _parse_package_xml(Path(root) / 'package.xml')
            if name:
                packages.add(name)
            dirs[:] = []
    return packages


def scan_workspace(src_root: Path) -> dict:
    """Scan src_root and return a manifest of packages and tracked files."""
    packages: dict[str, dict] = {}
    files_map: dict[str, dict] = {}
    pkg_roots: list[tuple[Path, str]] = []

    for root, dirs, files in os.walk(src_root):
        dirs[:] = sorted(d for d in dirs if d not in IGNORED_DIRS)
        root_path = Path(root)
        if 'package.xml' in files:
            pkg_xml = root_path / 'package.xml'
            name, deps, sha256 = _parse_package_xml(pkg_xml)
            if name:
                packages[name] = {
                    'rel_dir': root_path.relative_to(src_root).as_posix(),
                    'package_xml_sha256': sha256,
                    'deps': deps,
                }
                pkg_roots.append((root_path, name))

    pkg_roots.sort(key=lambda item: len(item[0].parts), reverse=True)

    for root, dirs, files in os.walk(src_root):
        dirs[:] = sorted(d for d in dirs if d not in IGNORED_DIRS)
        root_path = Path(root)
        owning_pkg = next(
            (name for pkg_dir, name in pkg_roots if root_path == pkg_dir or pkg_dir in root_path.parents),
            None,
        )
        if owning_pkg is None:
            continue
        for filename in sorted(files):
            if filename.endswith('.pyc'):
                continue
            file_path = root_path / filename
            try:
                stat = file_path.stat()
            except OSError:
                continue
            rel_path = file_path.relative_to(src_root).as_posix()
            files_map[rel_path] = {
                'pkg': owning_pkg,
                'mtime_ns': stat.st_mtime_ns,
                'size': stat.st_size,
            }

    return {'packages': packages, 'files': files_map}


def diff_manifest(manifest_file: Path, src_root: Path) -> dict:
    """Compare current workspace state against a saved manifest."""
    current = scan_workspace(src_root)
    if not manifest_file.is_file():
        return {
            'changed_pkgs': sorted(current['packages'].keys()),
            'removed_pkgs': [],
            'deps_changed': True,
            'full_rebuild_needed': True,
        }

    try:
        previous = json.loads(manifest_file.read_text(encoding='utf-8'))
    except (OSError, json.JSONDecodeError):
        return {
            'changed_pkgs': sorted(current['packages'].keys()),
            'removed_pkgs': [],
            'deps_changed': True,
            'full_rebuild_needed': True,
        }

    prev_pkgs = previous.get('packages', {})
    curr_pkgs = current['packages']
    prev_files = previous.get('files', {})
    curr_files = current['files']

    changed_pkgs: set[str] = set()
    removed_pkgs = sorted(set(prev_pkgs.keys()) - set(curr_pkgs.keys()))
    deps_changed = bool(removed_pkgs)

    for pkg_name, curr_meta in curr_pkgs.items():
        prev_meta = prev_pkgs.get(pkg_name)
        if prev_meta is None:
            changed_pkgs.add(pkg_name)
            deps_changed = True
            continue
        if curr_meta.get('package_xml_sha256') != prev_meta.get('package_xml_sha256'):
            changed_pkgs.add(pkg_name)
        if curr_meta.get('deps') != prev_meta.get('deps'):
            changed_pkgs.add(pkg_name)
            deps_changed = True
        if curr_meta.get('rel_dir') != prev_meta.get('rel_dir'):
            changed_pkgs.add(pkg_name)

    # Added or modified files
    for rel_path, curr_info in curr_files.items():
        prev_info = prev_files.get(rel_path)
        if (
            prev_info is None
            or prev_info.get('mtime_ns') != curr_info.get('mtime_ns')
            or prev_info.get('size') != curr_info.get('size')
            or prev_info.get('pkg') != curr_info.get('pkg')
        ):
            changed_pkgs.add(curr_info['pkg'])

    # Deleted or renamed-away files
    for rel_path, prev_info in prev_files.items():
        if rel_path not in curr_files:
            old_pkg = prev_info.get('pkg')
            if old_pkg and old_pkg in curr_pkgs:
                changed_pkgs.add(old_pkg)

    return {
        'changed_pkgs': sorted(changed_pkgs),
        'removed_pkgs': removed_pkgs,
        'deps_changed': deps_changed,
        'full_rebuild_needed': bool(removed_pkgs),
    }


def from_git_diff(src_root: Path, lines: list[str]) -> dict:
    """Parse `git diff --name-status -M` lines into affected packages and flags."""
    changed_pkgs: set[str] = set()
    deps_changed = False
    full_rebuild_needed = False

    for raw_line in lines:
        line = raw_line.strip()
        if not line:
            continue
        parts = line.split('\t')
        status = parts[0]
        paths = parts[1:]

        for rel in paths:
            if Path(rel).name == 'package.xml':
                deps_changed = True
                if status.startswith('D') or status.startswith('R'):
                    full_rebuild_needed = True

            target = src_root / rel
            if target.is_dir():
                pkg = _find_owning_package(target, src_root)
                if pkg:
                    changed_pkgs.add(pkg)
                else:
                    changed_pkgs.update(_find_packages_under(target))
            else:
                pkg = _find_owning_package(target, src_root)
                if pkg:
                    changed_pkgs.add(pkg)

    return {
        'changed_pkgs': sorted(changed_pkgs),
        'removed_pkgs': [],
        'deps_changed': deps_changed,
        'full_rebuild_needed': full_rebuild_needed,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest='command', required=True)

    diff_p = subparsers.add_parser('diff-manifest')
    diff_p.add_argument('manifest_file', type=Path)
    diff_p.add_argument('src_root', type=Path)

    save_p = subparsers.add_parser('save-manifest')
    save_p.add_argument('manifest_file', type=Path)
    save_p.add_argument('src_root', type=Path)

    git_p = subparsers.add_parser('from-git-diff')
    git_p.add_argument('src_root', type=Path)
    git_p.add_argument('lines', nargs='*')

    args = parser.parse_args()
    if args.command == 'diff-manifest':
        print(json.dumps(diff_manifest(args.manifest_file, args.src_root)))
    elif args.command == 'save-manifest':
        args.manifest_file.parent.mkdir(parents=True, exist_ok=True)
        args.manifest_file.write_text(
            json.dumps(scan_workspace(args.src_root)),
            encoding='utf-8',
        )
    elif args.command == 'from-git-diff':
        raw_lines = args.lines
        if not raw_lines and not sys.stdin.isatty():
            raw_lines = sys.stdin.read().splitlines()
        print(json.dumps(from_git_diff(args.src_root, raw_lines)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
