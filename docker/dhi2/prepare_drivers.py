#!/usr/bin/env python3
"""Prepare AI Worker-only checkouts, using the exact revisions used for CI."""

from pathlib import Path
import re
import subprocess
import tempfile

import yaml


ROOT = Path(__file__).resolve().parents[2]
DRIVERS = ROOT / '.dhi2'


def git(path, *args):
    return subprocess.check_output(['git', '-C', str(path), *args], text=True).strip()


def prepare(name, entry):
    version = str(entry['version'])
    url = f'https://github.com/ROBOTIS-GIT/{name}.git'
    if entry['url'] != url or not re.fullmatch('[0-9a-f]{40}', version):
        raise SystemExit(f'Expected a pinned ROBOTIS-GIT/{name} revision in ai_worker_ci.repos')
    dest = DRIVERS / name
    if not dest.exists():
        with tempfile.TemporaryDirectory(dir=DRIVERS) as tmp:
            stage = Path(tmp) / name
            stage.mkdir()
            git(stage, 'init', '--quiet')
            git(stage, 'remote', 'add', 'origin', url)
            git(stage, 'fetch', '--no-tags', '--depth=1', 'origin', version)
            git(stage, 'checkout', '--quiet', '--detach', version)
            stage.rename(dest)
    if (dest.is_symlink() or not (dest / '.git').is_dir()
            or Path(git(dest, 'rev-parse', '--show-toplevel')) != dest
            or git(dest, 'rev-parse', 'HEAD') != version):
        raise SystemExit(
            f'Expected {dest} at {version}. Preserve any edits and move the existing '
            'directory aside before starting again.')
    return version


if __name__ == '__main__':
    repos = yaml.safe_load((ROOT / 'ai_worker_ci.repos').read_text())['repositories']
    DRIVERS.mkdir(exist_ok=True)
    if DRIVERS.is_symlink():
        raise SystemExit(f'Refusing to populate symlink {DRIVERS}')
    revisions = [prepare(name, repos['utils/' + name])
                 for name in ('DynamixelSDK', 'dynamixel_hardware_interface')]
    print(*revisions)
