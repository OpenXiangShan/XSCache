# Clean prefetch side buffer

Enable with `L2Params(prefetchBufferEntries = 128)` for 128 64-byte lines
(8 KiB of data) **per slice**. The default, zero, retains the existing path.
The first implementation uses fully associative register tags and line storage.
Addresses in the buffer and its lookup/fill interfaces are `PA >> 6`.

Internal `pfSrcID` StashShared requests keep the existing producers, source
queues, allocator, TSHR transaction IDs and CHI link. In buffered mode a miss
issues CHI ReadClean (0x02). TSHR collects both data beats, checks for clean UC/SC,
and offers a full line to the slice buffer. Such a prefetch does not select an
L2 victim or write L2 tags, metadata or DataStorage. A full buffer drops the
arriving line. Duplicate incoming lines are discarded. Either outcome completes
the PF store handshake and releases the TSHR after its CHI transaction completes.
The fill arbiter may temporarily hold a completed line in its original TSHR.

PF lookup runs while the REQ RBE waits for Directory and is rechecked at REQ
execution, independently of Directory hit/miss:

| Directory | PF buffer | Demand action |
| --- | --- | --- |
| hit | miss | Existing L2 hit path |
| hit | hit | Existing L2 hit path; invalidate the PF copy |
| miss | hit | Transfer PF data to this demand TSHR; run normal L2 replacement/refill without another downstream read |
| miss | miss | Existing demand miss path |

ReadOnce transfers preserve PF source/depth in the installed L2 metadata;
the first later ReadShared/ReadUnique/MakeUnique consumes that identity.
The local refill supports ReadShared, ReadUnique, ReadOnce and MakeUnique in
the current model that defers permission/coherence handling. The full line is
owned by the demand TSHR before the PF slot is released; downstream backpressure
cannot lose it. An in-flight PF's same-PA demand waits in the existing REQ RBE
and can consume the completed PF line. If that PF was dropped, demand takes the
ordinary miss path instead. Other demand opcodes invalidate a matching PF copy
and retain their existing L2 behavior.

The buffer observes accepted slice RXSNP requests. It invalidates matching
lines for the same to-invalid set used by L2VPipeSNP: SnpUnique,
SnpPreferUnique, SnpCleanInvalid, SnpMakeInvalid, SnpUniqueStash,
SnpMakeInvalidStash, SnpUniqueFwd and SnpPreferUniqueFwd. The CHI SNP address
already omits three bits, so its buffer key is `RXSNP.Addr >> 3`. Other snoops
leave the buffer alone. Every snoop still goes through the original L2 path;
the buffer generates no snoop response or backpressure. Same-cycle invalidation
wins over lookup and same-PA fill. This is a resident-line invalidation hook,
not cancellation of future returns from already outstanding requests.

PBOP/VBOP/CDP algorithm modules and demand training predicates are unchanged.
A PF hit remains an L2 miss for training. PF source/depth travel with the
buffered data so existing CDP data scans can observe it, including the existing
special case for demand queued behind a CDP prefetch. Clean U/S provenance is
stored as one bit; the buffer has no dirty or writeback path.

Directed validation (outputs follow the repository build/out links):

```sh
mill -i XSCache.testtop.oceanus.runMain oceanus.TestTop_L2PrefetchBufferStorage
mill -i XSCache.testtop.oceanus.runMain oceanus.TestTop_L2PrefetchBufferDemand
mill -i XSCache.testtop.oceanus.runMain oceanus.TestTop_L2PrefetchBuffer
mill -i XSCache.testtop.oceanus.runMain oceanus.TestTop_L2PrefetchBuffer --observe
mill -i XSCache.testtop.oceanus.runMain oceanus.TestTop_L2PrefetchBufferLegacy
```

The observation variant checks CDP source/depth and exact line contents,
single merged scans for queued demands, and the existing buffered training
boundary. The top test also holds the demand return stalled across L2 commit.

ReadClean integration scope: the L2 directed environment returns clean UC/SC
responses and checks the exact outgoing opcode. The current in-tree OpenLLC,
DummyLLC and DongJiang decode tables do not accept ReadClean; their protocol
support is a separate integration prerequisite. A directed L2 pass does not
establish compatibility with these HNs. Dirty pass-through CompData is rejected.
