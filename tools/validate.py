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
import re
import shutil
import subprocess
import tempfile
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
INPUTS = ('DRV8701_F103', 'Handheld_F103', 'Shared', 'tests', 'tools')
STAGES = [
    ('control', 'tests/run_control_tests.py'),
    ('remote', 'tests/run_remote_tests.py'),
    ('ui', 'tests/run_ui_tests.py'),
    ('power', 'tests/run_power_tests.py'),
    ('layout', 'tests/check_build_layout.py'),
    ('car_elf', 'tests/run_firmware_tests.py'),
    ('motor_timing_elf', 'tests/run_motor_timing.py'),
    ('radio_elf', 'tests/run_radio_driver_tests.py'),
    ('handheld_radio_elf', 'tests/run_handset_radio_tests.py'),
    ('handheld_flash_elf', 'tests/run_handset_flash_tests.py'),
    ('paired_elf', 'tests/run_paired_firmware_tests.py'),
    ('impaired_link_elf', 'tests/run_link_impairments.py'),
]


def source_manifest():
    """Fingerprint inputs independently of a not-yet-created Git commit."""
    records = {}
    for directory in INPUTS:
        for path in sorted((ROOT / directory).rglob('*')):
            if path.is_file() and path.suffix.lower() in {
                '.c', '.h', '.s', '.ld', '.sct', '.uvprojx', '.py', '.txt'
            } and '__pycache__' not in path.parts:
                records[path.relative_to(ROOT).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
    encoded = json.dumps(records, sort_keys=True, separators=(',', ':')).encode()
    return {'sha256': hashlib.sha256(encoded).hexdigest(), 'files': records}


def validate_no_wizard(args):
    """Build the optional profile without touching either release ELF or source."""
    dest = ROOT / 'build' / 'no_wizard'
    dest.mkdir(parents=True, exist_ok=True)
    original = source_manifest()
    compiler = str(Path(args.cc).resolve()) if Path(args.cc).is_file() else args.cc
    with tempfile.TemporaryDirectory(dir=dest) as tmp:
        project = Path(tmp)
        for directory in INPUTS:
            shutil.copytree(ROOT / directory, project / directory,
                            ignore=shutil.ignore_patterns('__pycache__', 'Objects', 'Listings'))
        config = project / 'Shared' / 'project_config.h'
        code, count = re.subn(r'(?m)^#define APP_ENABLE_CALIBRATION_WIZARD [01]U$',
                              '#define APP_ENABLE_CALIBRATION_WIZARD 0U', config.read_text())
        if count != 1:
            raise RuntimeError('Could not locate the wizard switch in project_config.h')
        config.write_text(code)
        result = subprocess.run([sys.executable, 'tools/validate.py', '--cc', compiler,
                                 '--jobs', str(args.jobs)], cwd=project)
        out = project / 'build' / 'validation'
        reports = dest / 'validation'
        reports.mkdir(exist_ok=True)
        for path in out.iterdir():
            if path.suffix in ('.log', '.json'):
                (reports / path.name).write_text(path.read_text().replace(str(project) + os.sep, ''))
        if result.returncode:
            return result.returncode
        summary = json.loads((reports / 'summary.json').read_text())
        if not summary['passed'] or any(b['project_switches']['APP_ENABLE_CALIBRATION_WIZARD']
                                        for b in summary['builds']):
            raise RuntimeError('Unexpected profile or failed validation')
        if original != source_manifest():
            raise RuntimeError('Source changed during the isolated build')
        for build in summary['builds']:
            src = (project / build['elf']).with_suffix('.hex')
            if hashlib.sha256(src.read_bytes()).hexdigest() != build['hex_sha256']:
                raise RuntimeError('Unexpected image digest')
            shutil.copyfile(src, dest / src.name)
    print('PASS: wizard disabled. Reports and matching HEX files in build/no_wizard')
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cc', default=os.environ.get('ARM_CC', 'arm-none-eabi-gcc'))
    parser.add_argument('--jobs', type=int, default=min(8, os.cpu_count() or 1))
    parser.add_argument('--no-wizard', action='store_true',
                        help='validate an isolated copy with both calibration menus hidden')
    args = parser.parse_args()
    if args.no_wizard:
        return validate_no_wizard(args)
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
