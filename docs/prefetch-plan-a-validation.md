# Local validation: Scheme A and minimal owner observation

Date: 2026-12-11. Isolated worktree:
`/data/zhuy/pf-plan-a-owner-obs-20261211`, branch
`zy-pf-plan-a-owner-obs-20261211`.

## Identity and protected evidence

* Fixed XiangShan object: a010432303e5b9090fc92a0d92698f0d55aa8404.
  Its actual XSCache gitlink is 80025da7a28fdb0f862f56c224e65041acdc1df0.
* Fixed XSCache object 80025da was read from the local object database and
  used explicitly for worktree creation. The object-holder reference tree's
  HEAD is actually OFF commit 47a97249b2178483fc714b315505a5154156eb0d.
  Neither tree name nor HEAD was substituted for the pinned ON object.
* Original fixed path: L2Top.scala:682-709 arbitrates remote/direct/fallback/
  pfQueues into UpRXREQ; L2TSHRCtrl.scala:124-133 filters internal StashShared
  on that mixed input, then :230 connects admittedREQ to the allocator.
* New path: L2Top.scala:719 arbitrates ALL three internal branches, the
  L2PrefetchAdmission gate probes slice history, and :723 arbitrates remote
  before the unfiltered miss. L2TSHRCtrl.scala:133 is the dedicated query;
  :137 directly connects mixed UpRXREQ to admittedREQ.
* HEAD/index/config/status snapshots and SHA256 for all 51 existing
  ci-*.md/report.md files are stored in artifacts/reference-snapshot.json.
  Checks found all protected files and reference-tree state unchanged.
* Production L2PrefetchBuffer.scala and L2Params.scala are byte-identical to
  80025da. History capacity/replacement/confirmation/cancellation are unchanged.
* Local commits separate behavior (0f07f76) and observation (c858654).

## Reproduce

`python3 scripts/run-pf-plan-a-owner.py all` compiles only XSCache.compile,
XSCache.test.compile and XSCache.testtop.oceanus.compile, then runs the local
ChiselSim/Verilator directed suite. All three compile targets passed. Final logs for all 16 directed cases end
with EXIT=0; only failed/strengthened tests were rerun while fixing harness
setup and stale expectations, rather than repeating the whole suite.
The runner supports comma-separated names for selected reruns.

Build/out remain symlinks to this worktree's artifacts/build and artifacts/out
on /data/zhuy. TMPDIR and Java temporary paths also use build/tmp. Dependencies
were copied locally from the object-holder tree without its build outputs or
git metadata; their file hashes match the local reference copies and are
recorded in build/plan-a-owner/dependency-source-manifest.json. This records
actual local build inputs without claiming an independent submodule SHA
checkout attestation. Neither reference checkout was initialized or reconfigured.
No SSH, remote fetch, CI, SPEC, publication or push was used.

## Directed results

| Test | What it checks | Result |
| --- | --- | --- |
| storage | 128 entries, invalid-first, folded replacement, eight Invalid SNP classes, clear/lookup/fill and nonconsuming query | PASS |
| updates | RR mailbox drain, simultaneous updates, overflow, queued/incoming clear, fresh generation | PASS |
| transactions | committed satisfaction, both accepts/done, saved PA, cancellation, retirement and late clear | PASS |
| satisfied | real REQ RBE, Directory/DS, independently held writes and no premature confirmation | PASS |
| snoop-ready | 2,000 vectors compare factored accepted-SNP ready with original allocation policy | PASS |
| quota | existing 32-slot reservation/quota/demand-priority admission | PASS |
| top-on | demand history-address bypass, demand+hit same edge, source-queue fallback, real install/data and clears | PASS |
| top-off | no filtering, full allocator queues even a history-matching Recv; each miss issues exactly once | PASS |
| top-stub-on | real dedicated recvFallback, direct hit never enqueues again, normal install/clear behavior | PASS |
| top-stub-off | filter-off full-allocator fallback and per-address no loss/duplicate issue | PASS |
| admission-on | exhaustive remote/three-source/ready combinations and four-cycle holds; clear/lookup/fill | PASS |
| admission-off | same combinations, no alternate hit consumption or miss false handshake | PASS |
| owner | pre-edge proof, both accepts, completion/cancel/retire/replace and generation reset | PASS |
| owner-allocator | old owner classes, seven-cycle busy offers, visible competing demand and capacity != same-PA RBE blockage | PASS |
| owner-live | real prefetch and inclusive ReadOnce owners, RetryAck + P-credit pool grant/reissue, queued new PF cannot steal owner, blocked writes, clear/retire/reuse | PASS |
| train | two real slices, two Type-1 sources, mixed trainEnable and queued demand VA/source context | PASS |

Synthetic admission vectors: ON Q=140,H=112,E=28, with 28 simultaneous
external demand/history-consumption edges; OFF Q=56,H=0,E=56. These are test
vector results, not workload performance data. The owner allocator fixture
observed 336 candidate exposure cycles, 28 qualified same-address RBE blocked
cycles and 14 such cycles with competing demand; accepted-event conditions
remain false throughout held busy offers.

The stub and train harnesses need the existing phase1a/phase1b JVM properties,
which the new runner supplies. The legacy train entry also needed
Constantin.init(false) for standalone linking: local ChiselSim does not supply
its DPI tuning functions. The train run uses --noperf to omit PERF print
circuits; training checkers and all request/RBE/Directory behavior remain active.
Its two C++ compiler workers are capped, as are the other tests. The old
train driver also expected exactly ONE prefetched target per simultaneous pair.
Fixed 80025da L2Top.scala:384 already enables buffered=true, and
L2PrefetchTrainArb.scala:35-47 stores one train per slice, before PBOP's four-entry
input FIFO. The directed driver now requires exactly pair.size prefetched
hits, retaining every per-request context/enable assertion; production training
arbitration/queueing was not changed.

The final two-slice training run completed 8 external demands and 16 returned
data beats. Its independent checker reported accepts=12, executions=12,
pending=0 (including internal work), and one late hit with its own saved VA.
There were 4 slice-train admissions, 0 slice drops, 4 PBOP train admissions and
0 PBOP train drops. Both enabled simultaneous cold trains reached their
targets; mixed disabled/enabled selection also passed.

## Timing and limits

The tested emitted RTL passes firtool/Verilator elaboration and compilation
without combinational-cycle errors. Accepted-SNP ready remains factored from
its own PA, so accepted clear can suppress an OLD history hit on the same edge
without a history-to-REQ-to-SNP control loop. History hit/miss is combinational;
no query register or extra demand handshake stage was added. The extra owner
probe adds tag-comparison fanout only to observation, with no functional ready
fanout. Physical delay/fanout impact still requires synthesis and STA.

These are directed standalone/local integration simulations, including reduced
8-slot slices and the existing 32-slot allocator test. No production XiangShan
full-core/four-slice configuration build, physical timing closure, production
PERF dump reconciliation, CI or SPEC result is claimed. New event predicates
were tested directly through read-only probes; this is not a workload estimate
of potential merge benefit. All actual allocation/reuse/drop/retry behavior
remains the existing serial REQ-RBE behavior.

See prefetch-plan-a.md for Q/H/E and legacy sent_to_slice compatibility, and
prefetch-owner-observation.md for every counter, qualification and later
controlled same-RTL filter-on/off comparison.
