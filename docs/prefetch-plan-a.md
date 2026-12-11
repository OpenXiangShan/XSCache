# Scheme A: prefetch-only history admission

Base: XSCache 80025da7a28fdb0f862f56c224e65041acdc1df0, the gitlink of
XiangShan a010432303e5b9090fc92a0d92698f0d55aa8404.

Before: remote > Recv direct > recvFallback > pfQueues arbitration, then
mixed UpRXREQ history lookup and filtering in L2TSHRCtrl.
After: Recv direct > recvFallback > pfQueues arbitration, dedicated history
lookup and consume/miss gate, then remote > miss arbitration into UpRXREQ.
Both arbiters are combinational fixed-priority arbiters. No queue is added.

The slice UpRXREQ remains the mixed allocator input, and now every fire means
actual allocator acceptance. No history hit can fake this handshake. External
requests bypass history regardless of SrcID/opcode/address. A hit on the internal
branch can fire independently of an external request and allocator backpressure.
A miss can only fire when the original allocator accepts it.

Per slice, pfhistory_sliceN_processed is Q (gate input fire), the existing slice
pfhistory_filtered is H (gate consumes a history hit), and
pfhistory_sliceN_entered_allocator is E (gate output fire). Q = H + E on
every edge, including an arbitrary finite measurement window with consistent
perf clean/dump boundaries; there is no pipeline residue between these three.
Pending candidates that have not fired belong to none of Q/H/E. Existing
source-queue stale/sameAsChosen/issue-off drops and queue overwrites occur
before this boundary and also belong to none of Q/H/E.
The nine pfB_*_sent_to_slice fields retain their old Q semantics, including
history hits, at the new dedicated gate input. They cover source codes 1..9;
the explicit Q also covers source code 0, if ever offered. They are not E.
Directory satisfaction and install confirmations can lag E across a finite
window; existing update mailboxes are still lossy and overflow remains counted.

For the source queues, chosenFire still means selected queue-output consumption,
including history consumption, as it did at the old mixed filter. It does not
mean allocator admission. sameAsChosen and lastIssuedAddr retain that boundary.
Recv direct readiness includes history consumption, so a consumed Recv is never
enqueued again. Unaccepted Recv retains its old source/fallback overwrite-queue
semantics. TxnID source/depth encoding, overwrite handling, and training context
selection are unchanged. Internal history consumption supplies no external
training context and cannot become a TSHR training event.

History storage, capacity, invalid-first/random replacement, transaction proof,
mailboxes and clears are untouched. Same-edge accepted Invalid snoops/local
removals suppress old hits combinationally. The allocator's existing factored
SNP ready avoids the history-to-REQ-to-SNP combinational dependency. A clear
followed by a new acceptance still denotes a new generation. Filter-off makes
the gate a pure combinational pass-through, preserves the flattened priority,
and disables independent hit consumption; existing lastIssuedAddr queue dedup
is deliberately retained, as in the reference RTL.

See [owner qualification](prefetch-owner-observation.md) and
[local validation](prefetch-plan-a-validation.md) for boundaries and results.
