#!/usr/bin/env python3
"""Local directed verification only. No CI or performance workload commands."""
import importlib.util
from pathlib import Path
import concurrent.futures
import sys

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('history_suite', ROOT / 'scripts/run-pf-addr-history-v1.py')
suite = importlib.util.module_from_spec(spec)
spec.loader.exec_module(suite)
suite.DEST = ROOT / 'build/plan-a-owner'
suite.DEST.mkdir(parents=True, exist_ok=True)
TESTS = suite.TESTS + (
    ('admission-on', 'oceanus.TestTop_L2PrefetchAdmission', []),
    ('admission-off', 'oceanus.TestTop_L2PrefetchAdmission', ['--filter-off']),
    ('top-stub-on', 'oceanus.TestTop_L2PrefetchHistory', ['--stub']),
    ('top-stub-off', 'oceanus.TestTop_L2PrefetchHistory', ['--stub', '--filter-off']),
    ('owner', 'oceanus.TestTop_L2PrefetchOwner', []),
    ('owner-allocator', 'oceanus.TestTop_L2PrefetchOwnerAllocator', []),
    ('owner-live', 'oceanus.TestTop_L2PrefetchOwnerLive', []),
    ('train', 'oceanus.TestTop_L2Train', ['--mixed-enable', '--noperf']),
)
if __name__ == '__main__':
    mode = sys.argv[1] if len(sys.argv)>1 else 'all'
    if mode in ('compile','all'):
        for target in suite.TARGETS:
            if suite.run(['mill','--no-server',target],target):
                sys.exit(1)
    if mode != 'compile':
        cp = suite.classpath()
        tests = TESTS if mode in ('test','all') else [t for t in TESTS if t[0] in mode.split(',')]
        if not tests: raise SystemExit('unknown test: '+mode)
        def run_test(t):
            props = []
            if t[0].startswith('top-stub') or t[0] == 'train':
                props.append('-Doceanus.phase1a.ports=true')
            if t[0] == 'train':
                props.extend(['-Doceanus.phase1b.drive=true', '-Doceanus.phase1c2.check=true'])
            return suite.run(['java','-Xmx6g',*props,'-cp',cp,t[1],*t[2]],t[0])
        with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:
            results = list(pool.map(run_test,tests))
        sys.exit(int(any(results)))
