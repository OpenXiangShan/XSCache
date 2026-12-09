#!/usr/bin/env python3
"""Local address-history directed suite. Compile only the three allowed targets.
All logs, Java temporaries, generated RTL and simulator builds stay in this tree.
"""
from pathlib import Path
import concurrent.futures
import json
import os
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / 'build' / 'addr-history-v1'
DEST.mkdir(parents=True, exist_ok=True)
TMP = ROOT / 'build' / 'tmp'
TMP.mkdir(parents=True, exist_ok=True)
ENV = dict(os.environ, CCACHE_DISABLE='1', TMPDIR=str(TMP),
           JAVA_TOOL_OPTIONS='-Djava.io.tmpdir=' + str(TMP))
TARGETS = ('XSCache.compile', 'XSCache.test.compile', 'XSCache.testtop.oceanus.compile')
TESTS = (
    ('storage', 'oceanus.TestTop_L2PrefetchBufferReplacement', []),
    ('updates', 'oceanus.TestTop_L2PrefetchHistoryUpdates', []),
    ('transactions', 'oceanus.TestTop_L2PrefetchHistoryTxn', []),
    ('satisfied', 'oceanus.TestTop_L2PrefetchHistorySatisfied', []),
    ('snoop-ready', 'oceanus.TestTop_L2PrefetchHistorySnoopReady', []),
    ('quota', 'oceanus.TestTop_L2PrefetchTSHRQuota', []),
    ('top-on', 'oceanus.TestTop_L2PrefetchHistory', []),
    ('top-off', 'oceanus.TestTop_L2PrefetchHistory', ['--filter-off']),
)

def run(command, name):
    with (DEST / (name + '.log')).open('w') as log:
        log.write('COMMAND=' + repr(command) + '\n')
        log.flush()
        code = subprocess.run(command, cwd=ROOT, env=ENV, stdout=log, stderr=subprocess.STDOUT).returncode
        log.write('\nEXIT=' + str(code) + '\n')
    print(name, 'EXIT=' + str(code), flush=True)
    return code

def classpath():
    base = ROOT / 'out' / 'XSCache' / 'testtop' / 'oceanus'
    paths = []
    for item in json.loads((base / 'compileClasspath.json').read_text())['value']:
        path = item.split(':', 3)[3]
        paths.append(path)
        if path.endswith('/compile-resources'):
            paths.extend(str(Path(path).parent / p) for p in ('src/main/resources', 'resources'))
    paths.append(json.loads((base / 'compile.json').read_text())['value']['classes'].split(':', 3)[3])
    return ':'.join(dict.fromkeys(paths))

if __name__ == '__main__':
    mode = sys.argv[1] if len(sys.argv) > 1 else 'all'
    if mode in ('compile', 'all'):
        for target in TARGETS:
            if run(['mill', '--no-server', target], target):
                sys.exit(1)
    if mode != 'compile':
        cp = classpath()
        tests = TESTS if mode in ('test', 'all') else [t for t in TESTS if t[0] == mode]
        if not tests:
            raise SystemExit('unknown test: ' + mode)
        # Independent simulator builds; cap each Verilator build at two jobs.
        with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:
            results = list(pool.map(lambda t: run(['java', '-Xmx6g', '-cp', cp, t[1], *t[2]], t[0]), tests))
        sys.exit(int(any(results)))
