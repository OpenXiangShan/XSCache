#!/usr/bin/env python3
"""Run and retain directed and mixed DMA Stash integration cases."""

import argparse
import configparser
import json
from pathlib import Path
import re
import subprocess


def make_config(base, scenario, separated, seed, cmo=False):
    config = configparser.ConfigParser()
    config.read(base)
    dma = config['lunatic']
    dma['read.separated'] = str(int(separated))
    dma['stash.dma.scenario'] = scenario
    dma['stash.dma.expected'] = 'accept' if scenario == 'normal' else 'either' if scenario == 'mixed' else 'reject'
    dma['stash.dma.count'] = '32' if scenario == 'mixed' else '2' if scenario == 'normal' else '3'
    dma['stash.dma.address'] = str(0x90000000)
    dma['stash.dma.stride'] = '8192' if scenario == 'mixed' else '64'
    dma['stash.dma.interval'] = '256' if scenario == 'mixed' else '0'
    config['root']['stimulator.0'] = 'FuzzARI' if scenario == 'mixed' else ''
    config['root']['stimulator.0.enable'] = '1' if scenario == 'mixed' else '0'
    if scenario == 'mixed':
        config['stimulator.0'] = {
            'fuzz.ari.seed': str(seed), 'fuzz.ari.interval': '512', 'fuzz.ari.target': '100',
            'fuzz.ari.startup': '32', 'fuzz.ari.maximum.cycle': '12000',
            'fuzz.ari.range.tag': '16', 'fuzz.ari.range.set': '32', 'fuzz.ari.range.alias': '1',
            'fuzz.ari.memory.start': str(0x80000000), 'fuzz.ari.memory.end': str(0x80080000),
            'fuzz.ari.load.enable': '1', 'fuzz.ari.store.enable': '1', 'fuzz.ari.storeline.enable': '1',
            'fuzz.ari.evict.enable': '1', 'fuzz.ari.evict.ratio': '8', 'fuzz.ari.prefetch.enable': '0',
            'fuzz.ari.readonce.enable': '1', 'fuzz.ari.cmo.enable': str(int(cmo)), 'fuzz.ari.cmo.ratio': '8',
            'verbose': '0',
        }
    return config


def main():
    root = Path(__file__).resolve().parents[3]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--suite', choices=('all', 'corners', 'mixed'), default='all')
    parser.add_argument('--seeds', default='9101,9102,9103')
    parser.add_argument('--cycles', type=int, default=40000)
    parser.add_argument('--cmo', action='store_true', help='Also issue CMOs (currently reproduces a timeout even without Stash)')
    parser.add_argument('--cmo-control', action='store_true', help='Disable DMA Stash for a CMO-only control run; use with --suite mixed --cmo')
    parser.add_argument('--build-dir', type=Path, default=root / 'build/cohestra_v3_l2multichi')
    parser.add_argument('--config', type=Path, default=root / 'test/configs/config.xscache_lunatic_stash.ini')
    args = parser.parse_args()
    if args.cmo_control and (not args.cmo or args.suite != 'mixed'):
        parser.error('--cmo-control requires --suite mixed --cmo')
    build = args.build_dir.resolve()
    output = build / 'stash_regression'
    output.mkdir(parents=True, exist_ok=True)
    cases = []
    if args.suite != 'mixed':
        cases.extend((scenario, separated, None) for scenario in ('normal', 'full-set', 'hit', 'pressure')
                     for separated in (False, True))
    if args.suite != 'corners':
        cases.extend(('mixed', separated, int(seed)) for seed in args.seeds.split(',')
                     for separated in (False, True))
    report = {'generated_by': {'agent': 'Codex', 'model': 'GPT-6',
                              'framework': 'CHIron Cohestra/Lunatic + Verilator'}, 'cases': []}
    for scenario, separated, seed in cases:
        name = f'{scenario}_{"separated" if separated else "compdata"}'
        if seed is not None:
            name += f'_seed{seed}'
            if args.cmo:
                name += '_cmo'
            if args.cmo_control:
                name += '_control'
        ini = output / f'{name}.ini'
        log = output / f'{name}.log'
        with ini.open('w') as handle:
            config = make_config(args.config, scenario, separated, seed, args.cmo)
            if args.cmo_control:
                config['lunatic']['stash.dma.enable'] = '0'
            config.write(handle)
        with log.open('w') as handle:
            process = subprocess.run([str(build / 'cohestra_v3'), '-c', str(ini), '-n', str(args.cycles),
                                      '--no-log-file'], cwd=build, stdout=handle, stderr=subprocess.STDOUT)
        text = log.read_text(errors='replace')
        verdicts = re.findall(r'Stash DMA verdict: .*', text)
        passed = process.returncode == 0 and (args.cmo_control or
            (bool(verdicts) and verdicts[-1].startswith('Stash DMA verdict: PASS,')))
        entry = {'name': name, 'passed': passed, 'exit_code': process.returncode, 'cmo_control': args.cmo_control,
                 'config': str(ini), 'log': str(log), 'verdict': verdicts[-1] if verdicts else None}
        report['cases'].append(entry)
        print(f'{"PASS" if passed else "FAIL"} {name}', flush=True)
        if verdicts:
            print(f'  {verdicts[-1]}', flush=True)
        if not passed:
            errors = [line for line in text.splitlines() if '[error]' in line or 'Assertion failed' in line]
            for line in errors[-5:]:
                print(f'  {line}', flush=True)
            print(f'  log: {log}', flush=True)
        summary = output / ('summary_cmo_control.json' if args.cmo_control else 'summary_cmo.json' if args.cmo else 'summary.json')
        summary.write_text(json.dumps(report, indent=2) + '\n')
    failed = sum(not case['passed'] for case in report['cases'])
    print(f'{len(cases) - failed}/{len(cases)} passed; report: {summary}')
    return 2 if failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
