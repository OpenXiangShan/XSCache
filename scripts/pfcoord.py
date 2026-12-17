#!/usr/bin/env python3
"""Read single-core pfcoord PERF logs. One JSON object per dump per file."""
import argparse
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict, deque, namedtuple
from itertools import groupby
import json
from pathlib import Path
import re
import sys

Event = namedtuple("Event", "t kind si slot line src op bits reqs fills")
S, V = 4, 2
GROUPS = ("stream", "vbop", "other")
READS = {4: "rs", 16: "ru", 18: "mu"}
MASK = (1 << 48) - 1
FIELD = re.compile(r'\bpfcoord_(\w+),\s*(.*)')
REF = re.compile(r'([\w.@]+):\s*(bop_(?:redundant|useful|issued_downstream)|pfB_(?:stream|vbop)_\w+|'
                 r'pfobs_M[237]_\w+|L2TSHRAlloc_stallCycleCnt_REQ_total|accept|full|clock_cycle),\s*(\d+)\s*$')


def selected(x):
    a, b, c = ((x >> k) & 511 for k in (9, 18, 27))
    return x & 511 == a ^ (a >> 2) ^ b ^ (b >> 1) ^ c ^ (c >> 3) ^ (x >> 36)


def group(s):
    return {S: "stream", V: "vbop"}.get(s, "other")


def ratio(a, b):
    return a / b if b else None


def distribution(xs):
    xs = sorted(xs)
    cuts = [-1025, -257, -65, -17, -1, 0, 4, 16, 64, 256, 1024, 4096, 16384]
    offsets = [0] + [bisect_right(xs, c) for c in cuts] + [len(xs)]
    return dict(n=len(xs), p50=xs[(len(xs)-1)//2], p90=xs[(9*len(xs)-1)//10],
                p99=xs[(99*len(xs)-1)//100], upper=cuts + ["inf"],
                bins=[b-a for a, b in zip(offsets, offsets[1:])])


def parse(path):
    fields, refs, events = defaultdict(list), defaultdict(list), []
    with path.open(errors="replace") as log:
        for line in log:
            if 'pfcoord_' in line:
                m = FIELD.search(line)
                if not m:
                    continue
                key, val = m.groups()
                if key == "evt":
                    events.append(Event(*map(int, val.split())))
                else:
                    fields[key].append(int(val))
            elif any(x in line for x in ('bop_', 'pfB_', 'pfobs_M', 'stallCycleCnt_REQ_total',
                                          'accept,', 'full,', 'clock_cycle,')):
                m = REF.search(line)
                if m:
                    mod, key, val = m.groups()
                    if key in ('accept', 'full') and 'rxreq' not in mod.lower():
                        continue
                    if key.startswith('pfobs_') and not re.search(
                            r'entrance_(sum|samples)|occupancy_(sum|samples)|blocked(_Prefetch)?$|inflight_(sum|samples)', key):
                        continue
                    refs[mod, key].append(int(val))
    n = len(fields["cycle"])
    if not n or any(len(v) != n for v in fields.values()):
        raise ValueError("missing or inconsistent dumps, need one complete single-core log")
    if any(b <= a for a, b in zip(fields["cycle"], fields["cycle"][1:])):
        raise ValueError("non-increasing cycle, split runs or cores")
    events.sort()
    for i in range(n):
        f = {k: v[i] for k, v in fields.items()}
        ref = Counter()
        for (mod, k), vs in refs.items():
            if len(vs) == n:
                ref[mod+'.'+k if k in ('accept', 'full') else k] += vs[i]
        yield f, ref, events[:bisect_right(events, f["cycle"], key=lambda e: e.t)]


def check(f, ref):
    errors, rates = [], {}
    def eq(key, x, y):
        if x != y:
            errors.append(f"{key}: {x} != {y}")
    for k in ('pending_abort', 'bad_slot', 'unknown_internal'):
        eq(k, f[k], 0)
    for g in GROUPS:
        def n(k):
            return f[k+'_'+g]
        eq('slice_'+g, n('alloc')+n('reuse'), n('direct')+n('dequeue'))
        for k, delta in [('queue', n('enqueue')-n('dequeue')-n('drain')-n('overwrite')),
                         ('rbe', n('alloc')+n('reuse')-n('execute')),
                         ('resident', n('install')-sum(n('first_'+op) for op in READS.values())
                          -n('unused_evict')-n('unused_snoop')-n('remark'))]:
            eq(k+'_'+g, n('start_'+k)+delta, n('end_'+k))
        row = sum(f[f'suppress_{g}_on_{p}'] for p in (*GROUPS, 'unmarked'))
        if g != 'other':
            opposite = 'stream' if g == 'vbop' else 'vbop'
            rates[g+'_on_'+opposite] = ratio(f[f'suppress_{g}_on_{opposite}'], row)
            for suffix, value in [('sent_to_slice', n('alloc')+n('reuse')), ('redundant', row),
                                  ('sent_downstream', n('issue')),
                                  ('demand_hit', sum(n('first_'+op) for op in READS.values()))]:
                key = f'pfB_{g}_{suffix}'
                if key in ref:
                    eq(key, value, ref[key])
    for key, prefix in [('bop_redundant', 'suppress_'), ('bop_useful', 'first_'),
                        ('bop_issued_downstream', 'issue_')]:
        if key in ref:
            eq(key, sum(v for k, v in f.items() if k.startswith(prefix)), ref[key])
    if 'L2TSHRAlloc_stallCycleCnt_REQ_total' in ref:
        eq('req_stall', f['req_stall'], ref['L2TSHRAlloc_stallCycleCnt_REQ_total'])
    if f['cross_fresh_cpu_blocked_slots'] > f['cross_fresh_slots']:
        errors.append('blocked slot interval exceeds occupied interval')
    if 'vbop_pa_out' in f:
        eq("vbop_pa_out", f["vbop_pa_out"], f["enqueue_vbop"])
    return errors, rates


class Request:
    def __init__(self, arrival):
        self.a = arrival
        self.src = arrival.src
        self.admit = self.execute = self.stop = None
        self.issue = self.data = self.install = self.link = None
        self.suppressed = False
        self.repeated = None


def decode(events, slices):
    """Reconstruct FIFO and RBE ownership on one full PA, including warmup."""
    queues, offered, pending = defaultdict(deque), defaultdict(deque), defaultdict(deque)
    active, sends, requests, demands, stages = {}, defaultdict(deque), [], [], []
    for t, simultaneous in groupby(events, key=lambda e: e.t):
        rows = list(simultaneous)
        delivered = {}
        for e in rows:
            if e.kind == 6:
                offered[e.bits & 0xffffff, e.op].append(e)
            if e.kind == 2:
                q = queues[e.si, e.slot]
                if not q or q[0].src != e.src:
                    raise ValueError("queue owner")
                r = q.popleft()
                if e.bits:
                    r.stop = t
                elif e.si in delivered:
                    raise ValueError("multiple dequeues")
                else:
                    delivered[e.si] = r
        for e in rows:
            if e.kind == 1 or (e.kind == 3 and e.bits & 2):
                r = Request(e)
                requests.append(r)
                if e.kind == 1:
                    queues[e.si, e.slot].append(r)
                else:
                    if e.si in delivered:
                        raise ValueError("direct collision")
                    delivered[e.si] = r
            if e.kind != 3:
                continue
            if e.bits & 4:
                r = delivered.pop(e.si, None)
                if not r or r.src != e.src:
                    raise ValueError("slice owner")
            else:
                a = e
                if e.op in READS or e.op == 3:
                    q = offered[(e.bits >> 8) & 0xffffff, e.op]
                    if not q:
                        raise ValueError("missing external offer")
                    a = q.popleft()
                r = Request(a)
            r.admit = e
            pending[e.si, e.slot].append(r)
        if delivered:
            raise ValueError("unpaired dequeue")
        for e in rows:
            if e.kind not in (4, 5):
                continue
            if e.kind == 5:
                if sends[e.slot]:
                    r, retry = sends[e.slot].popleft()
                    if bool(e.bits & 1) == retry:
                        raise ValueError('CHI retry mismatch')
                    if not retry:
                        r.link = e
                continue
            k, b = (e.si, e.slot), e.bits
            src, written = (b >> 20) & 15, (b >> 24) & 15
            previous = active.get(k)
            if b & 1:
                if not pending[k]:
                    raise ValueError("execution without admission")
                r = pending[k].popleft()
                if r.src != e.src or e.op != r.admit.op or bool(b & (1 << 37)) == bool(r.admit.bits & 4):
                    raise ValueError("RBE mismatch")
                r.execute, r.suppressed = e, bool(b & 2)
                active[k] = r
                if (b >> 37) & 1 and (e.op in READS or e.op == 3):
                    demands.append(r)
            if b & (4 | 8 | 16 | 2048):
                # The non-flow REQ RBE cannot send or install on its own
                # execution edge. An old completion belongs to the prior REQ.
                r = previous
                if not r or r.src != (written if b & 16 else src):
                    raise ValueError("active owner")
                if b & (4 | 2048):
                    sends[(e.slot << (slices-1).bit_length()) | e.si].append((r, bool(b & 2048)))
                if b & 4:
                    if r.issue:
                        raise ValueError("multiple first issues")
                    r.issue = e
                if b & 8:
                    r.data = e
                if b & 16:
                    r.install = e
            if b & 16384:
                active.pop(k, None)
            stages.append(e)
    return requests, demands, stages


def order(first):
    if S not in first or V not in first:
        return 'only_'+group(next(iter(first))) if first else 'neither'
    a, b = first[S].a.t, first[V].a.t
    return 'same' if a == b else 'stream_first' if a < b else 'vbop_first'


def state(r, t):
    # Pre-edge snapshot. Arrival cohort ties are handled separately.
    if r.stop is not None and r.stop < t:
        return 'dropped'
    if not r.admit or r.admit.t >= t:
        return 'queued'
    if r.suppressed and r.execute.t < t:
        return 'suppressed'
    for name, stage in [('installed', r.install), ('returned', r.data), ('issued', r.issue)]:
        if stage and stage.t < t:
            return name
    return 'allocated'


def observe_line(rows, f, count, hist):
    start, end = f['start_cycle'], f['cycle']
    req, demand, stages = decode(rows, f['slices'])
    if not req:
        count['use_unknown'] += sum(d.execute.t >= start and bool(d.execute.bits & 32) for d in demand)
        return
    # Demand execution closes a prediction epoch, even on an ordinary miss.
    # Invalidation and non-prefetch retag also close it. Ties are ambiguous.
    boundaries = {}
    for e in stages:
        if e.bits & 64:
            boundaries[e.t] = 'evict' if e.bits & 128 else 'snoop' if e.bits & 256 else 'invalidate'
        elif e.bits & (1 << 35) and not e.bits & 16:
            boundaries[e.t] = 'retag'
        elif e.bits & (1 << 37) and e.op in READS:
            boundaries[e.t] = 'consume' if e.bits & 32 else 'demand'
        elif e.bits & 16 and (e.bits >> 16) & 15:
            boundaries[e.t] = 'remark'
    stops = sorted(boundaries)
    epochs = defaultdict(list)
    # A queue or RBE follower can straddle a boundary. Censor both the
    # departure and destination epochs, including a later apparent singleton.
    uncertain = set()
    for r in req:
        finish = r.stop if r.stop is not None else r.execute.t if r.execute else end+1
        if r.install:
            finish = max(finish, r.install.t)
        elif r.execute and not r.suppressed:
            finish = end+1
        lo, hi = bisect_left(stops, r.a.t), bisect_left(stops, finish)
        if lo != hi:
            uncertain.update(range(lo, hi+1))
        if r.a.t in boundaries:
            uncertain.update((lo, lo+1))
    # A later allocation of the same line must never reuse an old generation.
    latest = {}
    consumed = [t for t in stops if boundaries[t] == 'consume']
    removed = [t for t in stops if boundaries[t] in ('evict', 'snoop', 'invalidate', 'retag', 'remark')]
    window = set()
    for r in req:
        t, s = r.a.t, r.src
        epochs[bisect_left(stops, t)].append(r)
        if t >= start:
            count['arrival_'+group(s)] += 1
            window.add(s)
            if r.execute and r.execute.t >= start:
                count['arrival_exec_'+group(s)] += 1
            if s in (S, V) and 6-s in latest:
                peer = latest[6-s]
                prev = peer.a.t
                lo, hi = bisect_left(stops, prev), bisect_right(stops, t)
                kind = 'same_epoch' if hi == lo else boundaries[stops[hi-1]]
                if prev == t:
                    kind = 'tie'
                elif prev in boundaries or t in boundaries:
                    kind = 'unknown'
                elif hi > lo:
                    i = bisect_left(removed, t)
                    j = bisect_left(consumed, t)
                    used = j > 0 and consumed[j-1] > prev
                    if i and removed[i-1] > prev:
                        kind = boundaries[removed[i-1]]
                        if i > 1 and removed[i-2] > prev:
                            kind = 'multiple_generations'
                        elif kind == 'evict':
                            kind = 'used_evict' if used and consumed[j-1] < removed[i-1] else 'evict'
                    elif used:
                        kind = 'used_resident'
                if kind == 'same_epoch':
                    count['peer_state_'+group(s)+'_'+state(peer, t)] += 1
                if r.suppressed:
                    count['arrival_suppressed_'+group(s)+'_prior_'+kind] += 1
                count['prior_opposite_'+group(s)+'_'+kind] += 1
        latest[s] = r
    for s in window:
        if s in (S, V):
            count['unique_'+group(s)] += 1
    if S in window and V in window:
        count['unique_both'] += 1

    # Keep the hardware suppression evidence separate from a prior prediction.
    for r in req:
        if r.suppressed and r.execute.t >= start:
            marked = (r.execute.bits >> 16) & 15
            prior = group(marked) if marked else 'unmarked'
            count['suppressed_'+group(r.src)+'_on_'+prior] += 1
            hist['admit_to_suppress'].append(r.execute.t-r.admit.t)
            if r.src in (S, V) and marked == 6-r.src:
                count['cross_reuse' if r.admit.bits & 1 else 'cross_alloc'] += 1
                hist['cross_admit_to_suppress'].append(r.execute.t-r.admit.t)
    # Consecutive physical first sends, never counting a retry as a new send.
    issued = sorted((r for r in req if r.issue), key=lambda r: r.issue.t)
    changes = [e.t for e in stages if e.bits & (64 | 1024 | (1 << 36) | (1 << 35)) and not e.bits & 16]
    accesses = sorted(d.execute.t for d in demand)
    cpu = sorted(d.execute.t for d in demand if (d.execute.bits >> 28) & 31 in (2, 3, 4))
    other_ops = [e.t for e in stages if e.bits & (1 << 37) and e.op not in READS and e.op != 3]
    def between(times, a, b):
        return bisect_left(times, b) > bisect_right(times, a)
    for r in issued:
        if r.issue.t >= start:
            count['issue_'+group(r.src)] += 1
            count['issue_linked' if r.link else 'issue_link_unknown'] += 1
    consumption = [d.execute.t for d in demand if d.execute.bits & 32]
    consumption.sort()
    for a, b in zip(issued, issued[1:]):
        t, u = a.issue.t, b.issue.t
        kind = ('cpu' if between(cpu, t, u) else 'external_read' if between(accesses, t, u)
                else 'other_op' if between(other_ops, t, u) else 'no_read')
        change = 'changed' if between(changes, t, u) else 'stable'
        b.repeated = f'{group(a.src)}_{group(b.src)}_{kind}_{change}'
        if u >= start:
            count['repeat_'+b.repeated] += 1
            count['repeat_after_use' if between(consumption, t, u) else 'repeat_without_use'] += 1
            if a.link and b.link:
                count['both_link_'+b.repeated] += 1
            hist['consecutive_first_issues'].append(u-t)
    for d in demand:
        if d.execute.t >= start:
            hist['external_offer_to_slice'].append(d.admit.t-d.a.t)
            if d.a.op == 3:
                count['read_once'] += 1

    used = {d.execute.t: d for d in demand if d.execute.bits & 32}
    for index, cohort in epochs.items():
        close = stops[index] if index < len(stops) else None
        inside = [r for r in cohort if r.a.t >= start]
        first = {}
        for r in cohort:
            if r.src in (S, V):
                first.setdefault(r.src, r)
        label = order(first)
        ambiguous = index in uncertain
        if close is None:
            terminal = 'open'
        else:
            terminal = boundaries[close]
        if first and any(r.src in (S, V) for r in inside):
            bucket = ('unknown' if ambiguous else label if len(first) == 2 or close is not None else 'open')
            count['epoch_'+bucket] += 1
            count['terminal_'+terminal] += 1
            if len(first) == 2 and not ambiguous:
                for r in inside:
                    if r.src not in (S, V):
                        continue
                    for stage, seen in [('queue', r.a.kind == 1), ('dropped', r.stop is not None),
                                        ('alloc', r.admit and not r.admit.bits & 1),
                                        ('reuse', r.admit and r.admit.bits & 1),
                                        ('suppressed', r.suppressed), ('issue', r.issue),
                                        ('link', r.link), ('data', r.data), ('install', r.install)]:
                        if seen:
                            count['overlap_'+group(r.src)+'_'+stage] += 1
            if cohort[0].a.t < start:
                count['carry_in_epoch'] += 1
            for s in first:
                g = group(s)
                if any(r.src == s for r in inside):
                    count['epoch_den_'+g] += 1
                    count['epoch_class_'+g+'_'+bucket] += 1
                for r in inside:
                    if r.src == s:
                        count['request_class_'+g+'_'+bucket] += 1
            if not ambiguous and len(first) == 2:
                a, b = sorted(first.values(), key=lambda r: r.a.t)
                if b.a.t >= start:
                    count['second_'+label+'_'+('tie' if label == 'same' else state(a, b.a.t))] += 1
                    hist[label+'_cycles'].append(b.a.t-a.a.t)
                    hist[label+'_arrivals'].append((b.a.reqs-a.a.reqs) & MASK)
                    hist[label+'_installs'].append((b.a.fills-a.a.fills) & MASK)
                    if label != 'same':
                        for name, e in [('issue', a.issue), ('data', a.data), ('install', a.install)]:
                            if e and (close is None or e.t < close):
                                hist[label+'_'+name+'_to_second'].append(b.a.t-e.t)
        if close is None:
            for r in cohort:
                if r.stop is None and not r.suppressed:
                    count['end_'+state(r, end+1)] += 1
        if close is not None and close >= start and terminal in ('evict', 'snoop', 'invalidate'):
            for r in cohort:
                if r.install and r.install.t < close:
                    count['unused_'+terminal+'_'+group(r.src)] += 1
        if close not in used or close < start:
            continue
        d = used.pop(close)
        src = (d.execute.bits >> 16) & 15
        installs = [r for r in cohort if r.install and r.install.t < close]
        if ambiguous or len(installs) != 1 or installs[0].src != src:
            count['use_unknown'] += 1
            continue
        owner = installs[0]
        issued_by = group(owner.src) if owner.issue else 'unknown'
        count['path_'+label+'_issue_'+issued_by+'_install_'+group(owner.src)+'_use_'+group(src)] += 1
        earliest = {r.src for r in cohort if r.a.t == cohort[0].a.t}
        first_source = group(next(iter(earliest))) if len(earliest) == 1 else 'tie'
        count['first_predictor_'+first_source+'_use_'+group(src)] += 1
        before = {s: r for s, r in first.items() if r.a.t < d.a.t}
        late = any(r.a.t >= d.a.t for r in first.values())
        other = any(r.src not in (S, V) and r.a.t < d.a.t for r in cohort)
        origin = (d.execute.bits >> 28) & 31
        op = READS[d.a.op]
        count['use_'+op+'_'+order(before)+'_owner_'+group(src)] += 1
        count['use_context_'+str(origin)] += 1
        count['use_with_other' if other else 'use_no_other'] += 1
        if src in (S, V):
            counterpart = first.get(6-src)
            presence = ('absent' if counterpart is None else 'before' if counterpart.a.t < d.a.t
                        else 'tie' if counterpart.a.t == d.a.t else 'late')
            count['counterpart_'+group(src)+'_'+op+'_'+presence] += 1
            if (not any(r.src not in (S, V) for r in cohort) and counterpart is None
                    and owner.a.t < d.a.t and owner.issue):
                count['independent_use_'+group(src)+'_'+op] += 1
        if late:
            count['use_late_or_tie'] += 1
        if owner.repeated:
            count['repeat_use_'+owner.repeated] += 1
            if owner.issue.t < start:
                count['repeat_use_carry_in'] += 1
        hist['install_to_offer'].append(d.a.t-owner.install.t)
        if owner.issue:
            if owner.link:
                hist['issue_to_link'].append(owner.link.t-owner.issue.t)
            hist['issue_to_use'].append(close-owner.issue.t)
        else:
            count['use_issue_unknown'] += 1
    count['use_unknown'] += sum(t >= start for t in used)


def analyze(f, ref, events):
    errors, rates = check(f, ref)
    start = f['start_cycle']
    out = dict(fields=f, reference=ref, checks=errors, suppression_fraction=rates)
    reasons = []
    if f['cycle'] < start or f['cycle'] >= (1 << 48):
        reasons.append('unsupported_window')
    if f['lost'] or f['records_total'] >= 131072:
        reasons.append('cap')
    if len(events) != f['records_total'] or sum(e.t >= start for e in events) != f['records']:
        reasons.append('missing_packets')
    if len(set(events)) != len(events):
        reasons.append('duplicate_packets')
    if any(not 0 <= e.line < 1 << 42 or not selected(e.line) or e.kind not in range(1, 7)
           or (e.kind <= 4 and not 0 <= e.si < f['slices']) for e in events):
        reasons.append('bad_packet')
    if errors:
        reasons.append('counter_mismatch')
    out['trace_errors'] = reasons
    if reasons:
        return out
    count, hist = Counter(), defaultdict(list)
    for e in events:
        if e.t >= start:
            if e.kind == 1 or (e.kind == 3 and e.bits & 2):
                count[f'slice{e.si}_arrival_'+group(e.src)] += 1
            if e.kind == 4 and e.bits & 32:
                count['first_'+READS[e.op]+'_'+group((e.bits >> 16) & 15)] += 1
            if e.kind == 4 and e.bits & 2048:
                count['retry_send'] += 1
            if e.kind == 5:
                count['link_read'] += 1
    by_line = defaultdict(list)
    for e in events:
        by_line[e.line].append(e)
    for rows in by_line.values():
        try:
            if len({e.si for e in rows if e.kind <= 4}) > 1:
                raise ValueError('multiple slices for one line')
            if f['slices'] == 4:
                x = rows[0].line
                si = (x & 0x55555555555).bit_count() % 2 + 2*((x & 0xaaaaaaaaaaa).bit_count() % 2)
                if any(e.si != si for e in rows if e.kind <= 4):
                    raise ValueError('map4 mismatch')
            observe_line(rows, f, count, hist)
        except ValueError as err:
            reasons.append(str(err))
            return out
    observed_uses = sum(e.kind == 4 and e.t >= start and bool(e.bits & 32) for e in events)
    if count['use_unknown'] + count['use_no_other'] + count['use_with_other'] != observed_uses:
        raise ValueError("first-use conservation")
    for g in GROUPS:
        classified = sum(v for k, v in count.items() if k.startswith('request_class_'+g+'_'))
        if g != 'other' and classified != count['arrival_'+g]:
            raise ValueError('request conservation '+g)
    out['sample'] = count
    out['hist'] = {k: distribution(v) for k, v in hist.items()}
    rates = out['sample_fraction'] = {'use_unknown': ratio(count['use_unknown'], observed_uses)}
    for g in GROUPS[:2]:
        for op in READS.values():
            k = 'first_'+op+'_'+g
            rates[k] = ratio(count[k], f[k])
        rates['arrival_'+g] = ratio(count['arrival_'+g], f['direct_'+g]+f['enqueue_'+g])
        rates['issue_'+g] = ratio(count['issue_'+g], f['issue_'+g])
        opp = 'stream' if g == 'vbop' else 'vbop'
        rates['suppressed_'+g+'_on_'+opp] = ratio(count['suppressed_'+g+'_on_'+opp],
                                                   f['suppress_'+g+'_on_'+opp])
        rates['address_overlap_'+g] = ratio(count['unique_both'], count['unique_'+g])
        for unit, den in [('request', count['arrival_'+g]), ('epoch', count['epoch_den_'+g])]:
            p = unit+'_class_'+g+'_'
            both = sum(count[p+k] for k in ('same', 'stream_first', 'vbop_first'))
            unknown = count[p+'unknown'] + count[p+'open']
            if both + unknown + count[p+'only_'+g] != den:
                raise ValueError('classification does not conserve '+p)
            rates[unit+'_overlap_'+g] = ratio(both, den)
            rates[unit+'_unknown_'+g] = ratio(unknown, den)
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('paths', nargs='+', type=Path)
    parser.add_argument('--last', action='store_true', help='only final dump of each checkpoint')
    args = parser.parse_args()
    failed = False
    for path in args.paths:
        files = sorted(path.rglob('simulator_err.txt')) if path.is_dir() else [path]
        if not files:
            parser.error('no simulator_err.txt under '+str(path))
        for log in files:
            try:
                dumps = list(parse(log))
                for i, values in enumerate(dumps):
                    if args.last and i+1 < len(dumps):
                        continue
                    out = analyze(*values)
                    failed |= bool(out['trace_errors'])
                    print(json.dumps(dict(path=str(log), dump=i+1, **out), sort_keys=True))
            except (OSError, ValueError, KeyError, TypeError) as exc:
                failed = True
                print(json.dumps(dict(path=str(log), error=str(exc))))
    return int(failed)


if __name__ == '__main__':
    sys.exit(main())
