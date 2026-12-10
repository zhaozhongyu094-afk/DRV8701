#!/usr/bin/env python3
"""Build both targets, then validate actual sources and the freshly linked ELFs.

Requires GNU Arm/newlib-nano, host GCC, and tests/requirements.txt.
Stops at the first failed stage; never tests an old ELF after a failed build.
"""
from pathlib import Path
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
STAGES = [
    ('control', 'tests/run_control_tests.py'),
    ('remote', 'tests/run_remote_tests.py'),
    ('ui', 'tests/run_ui_tests.py'),
    ('power', 'tests/run_power_tests.py'),
    ('layout', 'tests/check_build_layout.py'),
    ('car_elf', 'tests/run_firmware_tests.py'),
    ('paired_elf', 'tests/run_paired_firmware_tests.py'),
]


def source_manifest():
    """Fingerprint inputs independently of a not-yet-created Git commit."""
    records = {}
    for directory in ('DRV8701_F103', 'Handheld_F103', 'Shared', 'tests', 'tools'):
        for path in sorted((ROOT / directory).rglob('*')):
            if path.is_file() and path.suffix.lower() in {
                '.c', '.h', '.s', '.ld', '.sct', '.uvprojx', '.py', '.txt'
            } and '__pycache__' not in path.parts:
                records[path.relative_to(ROOT).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
    encoded = json.dumps(records, sort_keys=True, separators=(',', ':')).encode()
    return {'sha256': hashlib.sha256(encoded).hexdigest(), 'files': records}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cc', default=os.environ.get('ARM_CC', 'arm-none-eabi-gcc'))
    parser.add_argument('--jobs', type=int, default=min(8, os.cpu_count() or 1))
    args = parser.parse_args()
    output = ROOT / 'build' / 'validation'
    output.mkdir(parents=True, exist_ok=True)
    initial = source_manifest()
    (output / 'source_manifest.json').write_text(json.dumps(initial, indent=2) + '\n')
    report = {
        'started_utc': datetime.now(timezone.utc).isoformat(),
        'source_sha256': initial['sha256'],
        'passed': False,
        'scope': 'host actual-source tests and linked ARM code with simulated peripherals; no physical board',
        'stages': [],
    }
    commands = [('build', [sys.executable, 'tools/build.py', '--target', 'all', '--cc', args.cc, '--jobs', str(args.jobs)])]
    commands += [(name, [sys.executable, path]) for name, path in STAGES]
    for name, command in commands:
        print('\n=== ' + name + ' ===', flush=True)
        start = time.monotonic()
        result = subprocess.run(command, cwd=ROOT, text=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (output / (name + '.log')).write_text(result.stdout, encoding='utf-8')
        print(result.stdout, end='' if result.stdout.endswith('\n') else '\n', flush=True)
        report['stages'].append({'name': name, 'passed': result.returncode == 0,
                                 'exit_code': result.returncode,
                                 'seconds': round(time.monotonic() - start, 3),
                                 'log': name + '.log'})
        if result.returncode:
            report['failed_stage'] = name
            break
    else:
        if source_manifest()['sha256'] != initial['sha256']:
            report['failed_stage'] = 'source_changed_during_validation'
            print('FAIL: source changed during validation; rerun after edits finish.', file=sys.stderr)
        else:
            report['passed'] = True
    report['finished_utc'] = datetime.now(timezone.utc).isoformat()
    report['builds'] = []
    if report['stages'][0]['passed']:
        for target in ('car', 'handheld'):
            report['builds'].append(json.loads((ROOT / 'build' / target / 'build_report.json').read_text()))
    (output / 'summary.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print('\n' + ('PASS' if report['passed'] else 'FAIL') + ': validation; details in build/validation/summary.json')
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
