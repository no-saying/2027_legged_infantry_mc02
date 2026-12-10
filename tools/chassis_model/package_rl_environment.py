#!/usr/bin/env python3
"""Create a relocatable ZIP of the current code, RL scaffold, and CAD model."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import zipfile


ROOT = Path(__file__).resolve().parents[2]
ARCHIVE_ROOT = 'wheelleg_rl_training_environment'
EXCLUDED_DIRS = {'.git', '.venv', '__pycache__', '.pytest_cache', '.mypy_cache',
                 '.codex', '.agents', '.aws', '.idea', '.vscode',
                 'build', 'dist', 'runs'}
EXCLUDED_SUFFIXES = {'.pyc', '.pyo', '.npz', '.mp4', '.gif', '.o', '.elf', '.hex',
                     '.bin', '.map', '.lst', '.d', '.so', '.a', '.dll', '.dylib', '.gz'}
EXCLUDED_MEDIA_SUFFIXES = {'.png', '.jpg', '.jpeg', '.webp'}


def excluded(path):
    rel = path.relative_to(ROOT)
    if any(part in EXCLUDED_DIRS for part in rel.parts):
        return True
    if path.name == '.DS_Store' or path.name.startswith('.env'):
        return True
    if path.suffix.lower() in EXCLUDED_SUFFIXES:
        return True
    if path.suffix.lower() in EXCLUDED_MEDIA_SUFFIXES:
        return True
    if path.suffix.lower() == '.csv' and 'assets/model' not in rel.as_posix():
        return True
    if path.suffix.lower() == '.gz' and 'lqr_speed_weight_sweep' in rel.parts:
        return True
    if 'archived_raw_candidate_1a5d07b7' in rel.parts:
        return True
    return False


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path,
                        default=ROOT/'dist'/'wheelleg_rl_training_environment.zip')
    args = parser.parse_args()
    output = args.output.expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    commit = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT,
                                     text=True).strip()
    paths = [path for path in ROOT.rglob('*') if path.is_file() and not excluded(path)]
    paths.sort(key=lambda path: path.relative_to(ROOT).as_posix())
    manifest = {
        'archive_root': ARCHIVE_ROOT,
        'base_commit': commit,
        'snapshot': 'Current working tree at packaging time, including modified and untracked source files.',
        'exclusions': [
            'Git metadata, build output, virtual environments, and training runs.',
            'Generated CSV logs, NPZ state dumps, images/videos, object files, firmware binaries, and archived raw DARE candidate.',
        ],
        'files': {},
    }
    with zipfile.ZipFile(output, 'w', compression=zipfile.ZIP_DEFLATED,
                         compresslevel=6, allowZip64=True) as archive:
        for path in paths:
            rel = path.relative_to(ROOT).as_posix()
            data = path.read_bytes()
            archive.writestr(f'{ARCHIVE_ROOT}/{rel}', data)
            manifest['files'][rel] = {'bytes': len(data), 'sha256': sha256(data)}
        manifest_bytes = (json.dumps(manifest, ensure_ascii=False, indent=2)+'\n').encode()
        archive.writestr(f'{ARCHIVE_ROOT}/bundle_manifest.json', manifest_bytes)
    print(json.dumps({'archive': str(output), 'base_commit': commit,
                      'files': len(paths)+1,
                      'bytes': output.stat().st_size,
                      'sha256': sha256(output.read_bytes())}, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
