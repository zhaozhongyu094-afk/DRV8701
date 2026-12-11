#!/usr/bin/env python3
"""Reproducible GNU Arm build using the same source lists as Keil projects.

Requires Python 3.9+ and GNU Arm Embedded (arm-none-eabi-gcc + newlib-nano).
python3 tools/build.py --target all
"""
from pathlib import Path
import argparse
import concurrent.futures
import hashlib
import json
import os
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
TARGETS = {'car': 'DRV8701_F103', 'handheld': 'Handheld_F103'}


def run(command):
    completed = subprocess.run([str(x) for x in command], cwd=ROOT,
                               text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if completed.returncode:
        raise RuntimeError(' '.join(map(str, command)) + '\n' + completed.stdout)
    return completed.stdout


def project(name):
    directory = ROOT / name
    tree = ET.parse(directory / (name + '.uvprojx'))
    sources = sorted({(directory / item.text.replace('\\', '/')).resolve()
                      for item in tree.findall('.//FilePath')
                      if item.text and item.text.lower().endswith('.c')})
    sources.append(ROOT / 'Shared' / 'startup_stm32f103xb_gcc.S')
    includes = tree.find('.//Cads/VariousControls/IncludePath').text
    includes = [(directory / item.replace('\\', '/')).resolve()
                for item in includes.split(';') if item]
    missing = [str(item) for item in sources + includes if not item.exists()]
    if missing:
        raise RuntimeError('Missing project paths:\n' + '\n'.join(missing))
    return directory, sources, includes


def build(target, cc, jobs):
    name = TARGETS[target]
    directory, sources, includes = project(name)
    output = ROOT / 'build' / target
    output.mkdir(parents=True, exist_ok=True)
    compiler = Path(cc)
    prefix = compiler.with_suffix('').name.removesuffix('gcc')
    objcopy = compiler.with_name(prefix + 'objcopy' + compiler.suffix)
    size_tool = compiler.with_name(prefix + 'size' + compiler.suffix)
    flags = ['-mcpu=cortex-m3', '-mthumb', '-mfloat-abi=soft', '-Os', '-g3',
             '-std=c99', '-fno-short-enums', '-ffunction-sections', '-fdata-sections', '-fno-common',
             '-fno-strict-aliasing', '-fstack-usage', '-Wall', '-Wextra',
             '-Wno-unused-parameter', '-Werror=implicit-function-declaration',
             '-Werror=return-type', '-DUSE_HAL_DRIVER', '-DSTM32F103xB',
             '-DHSE_VALUE=8000000U']
    for include in includes:
        flags += ['-I', str(include)]

    # Record resolved shared switches from the same preprocessor as the firmware.
    # Native ELF tests use this evidence instead of guessing a profile from source text.
    switches = ['APP_ENABLE_CALIBRATION_WIZARD']
    config_probe = output / 'project_switches.c'
    probe = ['#include "project_config.h"']
    for switch in switches:
        probe += ['#if ' + switch, '"' + switch + '=1"', '#else',
                  '"' + switch + '=0"', '#endif']
    config_probe.write_text('\n'.join(probe) + '\n')
    switch_values = {}
    for line in run([cc, *flags, '-E', '-P', config_probe]).splitlines():
        if line.strip().startswith('"APP_'):
            key, value = json.loads(line.strip()).split('=')
            switch_values[key] = int(value)

    def compile_one(src):
        object_name = str(src.relative_to(ROOT)).replace('/', '__').replace('\\', '__') + '.o'
        obj = output / object_name
        log = run([cc, *flags, '-MMD', '-MP', '-c', src, '-o', obj])
        return obj, log

    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:
        compiled = list(pool.map(compile_one, sources))
    warnings = ''.join(log for _, log in compiled)
    elf = output / (name + '.elf')
    linker = directory / 'linker' / (name + '_FLASH.ld')
    linklog = run([cc, '-mcpu=cortex-m3', '-mthumb', '-mfloat-abi=soft',
                  '-nostartfiles', '--specs=nano.specs', '--specs=nosys.specs',
                  '-T', linker, '-Wl,--gc-sections,--print-memory-usage',
                  '-Wl,-Map=' + str(output / (name + '.map')),
                  *[obj for obj, _ in compiled], '-Wl,--start-group', '-lc', '-lm',
                  '-Wl,--end-group', '-o', elf])
    run([objcopy, '-O', 'ihex', elf, output / (name + '.hex')])
    run([objcopy, '-O', 'binary', elf, output / (name + '.bin')])
    size = run([size_tool, elf])
    (output / 'build.log').write_text(warnings + linklog + size, encoding='utf-8')
    row = size.strip().splitlines()[-1].split()
    text_size, data_size, bss_size = map(int, row[:3])
    sections = {}
    for line in run([size_tool, '-A', elf]).splitlines():
        items = line.split()
        if len(items) >= 2 and items[0].startswith('.'):
            sections[items[0]] = int(items[1])
    static_ram = sections.get('.data', 0) + sections.get('.bss', 0)
    reserved_ram = static_ram + sections.get('._user_heap_stack', 0)
    report = {'target': target, 'compiler': run([cc, '--version']).splitlines()[0],
              'project_switches': switch_values,
              'source_files': len(sources), 'flash_bytes': text_size + data_size,
              'ram_static_bytes': static_ram, 'ram_reserved_bytes': reserved_ram,
              'ram_stack_heap_reserve_bytes': sections.get('._user_heap_stack', 0),
              'flash_limit_bytes': 62 * 1024, 'ram_limit_bytes': 20 * 1024,
              'hex_sha256': hashlib.sha256((output / (name + '.hex')).read_bytes()).hexdigest(),
              'elf': str(elf.relative_to(ROOT)), 'warnings': warnings}
    (output / 'build_report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    print(target + ': ' + size.strip().splitlines()[-1])
    if warnings:
        print(warnings, file=sys.stderr)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target', choices=['all', *TARGETS], default='all')
    parser.add_argument('--cc', default=os.environ.get('ARM_CC', 'arm-none-eabi-gcc'))
    parser.add_argument('--jobs', type=int, default=min(8, os.cpu_count() or 1))
    args = parser.parse_args()
    cc = shutil.which(args.cc)
    if not cc:
        parser.error('GNU Arm compiler not found; install gcc-arm-none-eabi or pass --cc /path/to/arm-none-eabi-gcc')
    reports = [build(target, cc, args.jobs) for target in (TARGETS if args.target == 'all' else [args.target])]
    print(json.dumps([{**{k:v for k,v in r.items() if k!='warnings'}, 'compiler_warning_lines':len(r['warnings'].splitlines())} for r in reports], ensure_ascii=False, indent=2))


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
