#!/usr/bin/env python3
"""Discover and dispatch experiment entry points without changing their protocols."""
import argparse
import json
from pathlib import Path
import shlex
import subprocess
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent


def main():
    registry = json.loads((HERE / 'registry.json').read_text())
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='action', required=True)
    sub.add_parser('list', help='列出场景与入口')
    sub.add_parser('check', help='只检查文件、兼容路径，不启动 ROS 或 Docker')
    run = sub.add_parser('run', help='运行指定实验；-- 之后原样传入实验参数')
    run.add_argument('--dry-run', action='store_true', help='仅打印命令，不执行')
    run.add_argument('name', choices=registry)
    run.add_argument('args', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    if args.action == 'list':
        for name, meta in registry.items():
            print(f"{name:16} {meta['description']}\n  experiments/{meta['entry']}")
        return 0
    if args.action == 'check':
        failures = []
        for name, meta in registry.items():
            if not (HERE / meta['entry']).is_file():
                failures.append(f"{name}: {meta['entry']}")
        manifest = json.loads((HERE / 'migration_manifest.json').read_text())
        for section in ('tools', 'records', 'directories'):
            for old, new in manifest[section].items():
                legacy, canonical = ROOT / old, ROOT / new
                if not legacy.is_symlink() or not canonical.exists() or legacy.resolve() != canonical.resolve():
                    failures.append(f'{old} -> {new}')
        print('\n'.join(failures) if failures else '目录与所有兼容入口检查通过；未启动任何服务。')
        return int(bool(failures))
    meta = registry[args.name]
    command = [sys.executable if meta['runner'] == 'python' else 'bash', str(HERE / meta['entry'])]
    forwarded = args.args[1:] if args.args[:1] == ['--'] else args.args
    command += forwarded
    if args.dry_run:
        print(shlex.join(command))
        return 0
    return subprocess.call(command, cwd=ROOT)


if __name__ == '__main__':
    raise SystemExit(main())
