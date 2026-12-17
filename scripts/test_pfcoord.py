"""Offline invariants and adversarial cases. Optionally check TestCoord stdout."""
import sys
from collections import Counter, defaultdict
from pathlib import Path
from pfcoord import Event, analyze, decode, distribution, observe_line, parse, selected


def evt(t, kind, src, bits, slot=0, si=0):
    return Event(t, kind, si, slot, 513, src, 0, bits, 0, 0)


def synthetic():
    # Independent FIFO lanes offer the same line on the same edge.
    rows = [evt(0, 1, 2, 0, 2), evt(0, 1, 4, 0, 0),
            evt(1, 2, 2, 1, 2), evt(1, 2, 4, 2, 0)]
    c = Counter()
    observe_line(rows, dict(start_cycle=0, cycle=10, slices=4), c, defaultdict(list))
    assert c['epoch_same'] == c['second_same_tie'] == 1
    assert c['request_class_stream_same'] == c['request_class_vbop_same'] == 1
    # RetryAck, credit, second link flit. Slice 3, slot 2 -> TxnID 11.
    rows = [evt(1, 3, 4, 6, 2, 3), evt(2, 4, 4, 1, 2, 3),
            evt(3, 4, 0, 4 << 20 | 4, 2, 3), evt(4, 5, 0, 1, 11),
            evt(5, 4, 0, 4 << 20 | 1 << 33, 2, 3),
            evt(6, 4, 0, 4 << 20 | 4096, 2, 3),
            evt(7, 4, 0, 4 << 20 | 2048, 2, 3), evt(8, 5, 0, 0, 11),
            evt(9, 4, 0, 4 << 20 | 8, 2, 3), evt(10, 4, 0, 4 << 24 | 16, 2, 3)]
    req, _, _ = decode(rows, 4)
    assert len(req) == 1 and req[0].issue.t == 3 and req[0].link.t == 4 and req[0].install.t == 10
    # Same PA, independent sends separated by a useful hit and eviction.
    # The second send must not enter the no-read group. Distinct entry IDs
    # and a late same-source reappearance cannot revive the old mark.
    rows = [evt(0, 3, 4, 6), evt(1, 4, 4, 1), evt(2, 4, 0, 4 << 20 | 4),
            evt(3, 5, 0, 1), evt(4, 4, 0, 4 << 24 | 16),
            evt(5, 6, 0, 0)._replace(op=4), evt(5, 3, 0, 0)._replace(op=4),
            evt(6, 4, 0, 1 << 37 | 2 << 28 | 4 << 16 | 33)._replace(op=4),
            evt(7, 4, 0, 192), evt(8, 3, 2, 6), evt(9, 4, 2, 1),
            evt(10, 4, 0, 2 << 20 | 4), evt(11, 5, 0, 1)]
    c = Counter()
    observe_line(rows, dict(start_cycle=0, cycle=11, slices=1), c, defaultdict(list))
    assert c['repeat_stream_vbop_cpu_changed'] == c['prior_opposite_vbop_used_evict'] == 1
    assert not c['repeat_without_use']
    # A prediction queued through an invalidation censors both epochs.
    c = Counter()
    observe_line([evt(1, 1, 2, 0, 2), evt(2, 4, 0, 192), evt(3, 2, 2, 1, 2),
                  evt(4, 1, 4, 0, 4)], dict(start_cycle=0, cycle=5, slices=1), c, defaultdict(list))
    assert c['epoch_unknown'] == 2
    for bad in [[evt(1, 2, 4, 0)], [evt(1, 4, 4, 1)], rows[:3]+[rows[2]]]:
        try:
            decode(bad, 4)
        except ValueError:
            continue
        raise AssertionError('orphan/collision silently accepted')
    d = distribution(list(range(-50, 50)))
    assert [d[k] for k in ('p50', 'p90', 'p99')] == [-1, 39, 48] and sum(d['bins']) == 100
    for base in (0, 1 << 25, 1 << 32, 1 << 40):
        bins = Counter()
        for x in range(base, base+(1 << 24), 512):
            a, b, c = ((x >> k) & 511 for k in (9, 18, 27))
            line = x | (a ^ (a >> 2) ^ b ^ (b >> 1) ^ c ^ (c >> 3) ^ (x >> 36))
            assert selected(line) and not selected(line ^ 1)
            si = ((line & 0x55555555555).bit_count() % 2 + 2*((line & 0xaaaaaaaaaaa).bit_count() % 2))
            bins[si, line & 1023] += 1
        assert len(bins) == 4096 and set(bins.values()) == {8}
    print('PASS ties, retry, orphan, collision, quantiles, 4 x 4096 slice/set bins')


def directed(log):
    a, b = list(parse(log))
    x, y = analyze(*a), analyze(*b)
    assert not x['trace_errors'] and not y['trace_errors']
    assert x['fields']['suppress_vbop_on_stream'] == 1
    assert x['fields']['suppress_stream_on_vbop'] == 2
    assert x['fields']['suppress_vbop_on_unmarked'] == 1
    assert x['fields']['pf_reuse_active_cross'] == 1
    assert x['sample']['use_context_2'] == 5 and y['sample']['use_context_2'] == 7
    assert x['fields']['first_mu_vbop'] == x['sample']['read_once'] == 1
    assert x['sample']['second_stream_first_installed'] == x['sample']['second_vbop_first_issued'] == 1
    assert x['sample']['prior_opposite_vbop_evict'] == x['sample']['prior_opposite_vbop_snoop'] == 1
    for prefix in ('repeat', 'repeat_use', 'both_link'):
        assert x['sample'][prefix+'_stream_vbop_no_read_changed'] == 2
    assert x['sample']['end_issued'] == y['sample']['carry_in_epoch'] == 1
    assert y['sample']['use_with_other'] == 1 and y['sample']['independent_use_vbop_ru'] == 1
    assert y['fields']['overwrite_vbop'] > 0 and y['fields']['drain_stream'] > 0
    assert y['hist']['install_to_offer']['bins'][3] + y['hist']['install_to_offer']['bins'][4] > 0
    assert y['fields']['start_cycle'] == x['fields']['cycle']+1
    assert max(Counter(e.t for e in b[2]).values()) >= 2
    for f, ref, events in (a, b):
        assert 'missing_packets' in analyze(f, ref, events[1:])['trace_errors']
        assert 'duplicate_packets' in analyze(f, ref, events+[events[-1]])['trace_errors']
        assert 'cap' in analyze(dict(f, lost=1), ref, events)['trace_errors']
        assert analyze(dict(f, bad_slot=1), ref, events)['checks']
        assert 'sample' not in analyze(dict(f, bad_slot=1), ref, events)
    print('PASS two dumps, attribution, cross-window ownership, traffic, censoring and conservation')


if __name__ == '__main__':
    synthetic()
    if len(sys.argv) > 1:
        directed(Path(sys.argv[1]))
