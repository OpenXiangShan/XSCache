# Minimal TSHR owner observation (no merge behavior)

This patch adds no allocation, merge, drop, retry, cancellation or arbitration
policy. All new outputs terminate at counters, assertions or test probes.
Existing L2TSHRAlloc_stallCycleCnt_REQ_total is a mixed selected-REQ aggregate;
bop_redundant_after_demand is an execution-time classification. Neither can
identify a hidden post-history candidate or prove its old owner's compatible
installation responsibility, so only the eight counters below are added.

## Qualification and lifetime

The live TSHR already supplies its PA, validity and exact REQ-RBE busy bit.
A separate four-bit observation state (kind:2, Directory accepted:1, data
accepted:1) holds a conservative proof of unfinished compatible installation:

* Start only at real REQ execution, with a cold Directory result (no hit or I),
  and an existing REQ FSM scheduling a compatible downstream full-line read.
* Prefetch owner: internal SrcID + StashShared, including source code 0.
* Demand owner: external SrcID + ReadShared/ReadUnique, or inclusive ReadOnce.
  MakeUnique has no data fetch; permission upgrades, resident hits, queued-only
  requests, other operations and uncertain states do not acquire this proof.
* The proof includes scheduled TXREQ backpressure, outstanding responses,
  RetryAck/PCrdGrant and reissue gaps, replacement waits and unfinished real
  Directory/DS writes. Retries do not start new owners.
* Both Directory and data write accepts must have been observed, then both
  proxies must report done with valid local metadata to end installation.
  Done alone (including its initial default value) is insufficient. The
  completion edge is conservatively excluded from owner classification.
* Same-address clear, invalid local metadata write, cancellation or buffer
  discard immediately suppresses qualification and clears it on the edge.
  Real retirement, or an incompatible new vPipe execution/unsatisfied EVB
  phase, also clears it. A redundant StashShared execution does not transfer
  the old unfinished installation to the queued request.
* A same-edge cancel/new execution is conservatively unqualified. A subsequent
  fresh compatible execution starts a new proof with both accept bits reset.
  No proof crosses a TSHR slot generation. Retirement is checked from old RBE
  occupancy and old vPipe state before incoming REQ acceptance can extend life.

Only the actual allocator reuse vector classifies accepted requests. Its owner
kind is the old register state, with same-edge cancel/retirement/completion
suppression, before the new request can execute or overwrite any payload.
A same-edge allocation by an earlier allocator cluster is a fresh slot, not an
old owner; it is outside the three reuse counters.

## Visibility and counter definitions

C = valid candidate at the dedicated history gate OUTPUT (a history miss, or
any internal prefetch when filtering is disabled). E = that candidate fire,
which is actual mixed REQ/allocator acceptance. The original allocator reuse
vector provides acceptance matches. Waiting observation needs one additional
read-only comparison port over the EXISTING live allocator tags: the selected
mixed REQ address cannot describe a prefetch hidden by demand. No addresses,
shadow CAM, per-address generations or source matrix are stored for observation.

D = any actual valid external demand request among target-slice-qualified
preArb_UpREQs(i), before remote arbitration: ReadShared, ReadUnique, MakeUnique,
ReadOnce, ReadNoSnp, WriteNoSnpPtl/Full, WriteUniquePtl/Full. These offers may
be stalled. Maintenance hints are not inferred to be demand; requests mapped
to other slices never assert D for this slice.

B = C matches a valid TSHR with a qualified prefetch/demand owner AND that
TSHR's REQ RBE cannot accept (the exact existing busy.REQ). Reservation-only
slots are excluded from B: reservation rejection is a different reason.

Counters live under each slices_N.tshrAlloc:

| Name | Exact condition | Unit |
| --- | --- | --- |
| pfowner_accept_prefetch | E && existing reuse.REQ && old kind=Prefetch | requests |
| pfowner_accept_demand | E && existing reuse.REQ && old kind=Demand | requests |
| pfowner_accept_other | E && existing reuse.REQ && old kind=None | requests |
| pfowner_candidate_cycles | C | slice-cycles |
| pfowner_candidate_qualified_cycles | C && same-PA qualified old owner | slice-cycles |
| pfowner_rbe_blocked_cycles | B | slice-cycles |
| pfowner_rbe_blocked_demand_cycles | B && D | slice-cycles |
| pfowner_demand_priority_cycles | C && D | slice-cycles |

Accepted reuse classes are exclusive and sum to the number of accepted
internal prefetches reusing an OLD same-PA TSHR. Their sum is <= E; the remainder
contains fresh allocations (including same-edge cross-cluster allocation).
Unknown owner is not proof that a merge is impossible. The compatible counts
are a conservative opportunity subset, not a ready-to-enable merge policy.

Candidate exposure repeats during backpressure; it is not a request count.
B identifies an unavoidable same-address RBE admission blocker for that
candidate, even when demand prevents its selection. It does not claim RBE is
the sole cause of waiting, or that the candidate won REQ arbitration. D and B
are deliberately NONEXCLUSIVE; their intersection is measured explicitly.
SNP/EVB/allocator cluster priority, capacity, quota and reservation can be
additional blockers. candidate.valid && !ready is never used as a busy-RBE
substitute. No summing exposure/priority/busy-cycle counters as disjoint costs.

The busy measurement refers to a duplicate candidate waiting to enter the RBE,
not that already queued duplicate's residence time. Reuse accepts demonstrate
REQ-RBE occupancy events. Existing L2RBE_L2BufferedREQ_stallCycleCnt_* counters
measure actual queued residence/stall causes, but do not fully attribute them
to duplicate prefetches. No full queued-residence/source matrix is added here.

## Later controlled comparison

Use this same RTL and workload/configuration, toggling only
prefetchHistoryFilterEnable. Keep history entries/replacement, issue controls,
TSHR count, perf windows and all other settings equal. Check Q=H+E and the
legacy source-Q sums (allowing source 0). Filter-off must have H=0 and Q=E.
Compare H/Q, E, accepted compatible-owner counts/E, and separately candidate,
qualified, RBE-blocked and demand-overlap slice-cycles. Use consistent window
start/end boundaries: request accepts may precede execution/install/retirement
and pending observations at the edges do not necessarily reconcile to events
in the same finite window. Busy cycles and accepted opportunities cannot be
converted to performance gains, saved cycles or a safe merge count.
