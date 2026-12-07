# Clean prefetch side buffer

Enable with `L2Params(prefetchBufferEntries = 128)` for 128 64-byte lines
(8 KiB of data) **per slice**. The default, zero, retains the existing path.
The first implementation uses fully associative register tags and line storage.
Addresses in the buffer and its lookup/fill interfaces are `PA >> 6`.

Internal `pfSrcID` StashShared requests keep the existing producers, source
queues, allocator, TSHR transaction IDs and CHI link. In buffered mode a miss
issues CHI ReadClean (0x02). TSHR collects both data beats, checks for clean UC/SC,
and offers a full line to the slice buffer. Such a prefetch does not select an
L2 victim or write L2 tags, metadata or DataStorage. Fills use the lowest free
slot, including a slot released by demand consumption or invalidating snoop on
the same edge. If none is free, an otherwise eligible fill replaces the lowest
valid, non-removing slot. This fixed priority adds no replacement state.
Duplicate incoming lines are discarded without refreshing the resident entry.
Invalidated/killed fills are still discarded. Each outcome completes
the PF store handshake and releases the TSHR after its CHI transaction completes.
The fill arbiter may temporarily hold a completed line in its original TSHR.

PF lookup runs while the REQ RBE waits for Directory and is rechecked at REQ
execution, independently of Directory hit/miss:

| Directory | PF buffer | Demand action |
| --- | --- | --- |
| hit | miss | Existing L2 hit path |
| hit | hit | Existing L2 hit path; invalidate the PF copy |
| miss | hit | ReadShared/ReadOnce transfer PF data to this demand TSHR and refill L2 locally; other demands discard the PF copy and retain the existing L2 path |
| miss | miss | Existing demand miss path |

ReadOnce transfers preserve PF source/depth in the installed L2 metadata;
the first later ReadShared/ReadUnique/MakeUnique consumes that identity.
The local refill supports ReadShared and ReadOnce. ReadUnique and MakeUnique
discard the PF copy and use the existing Directory/downstream permission path.
The full line is owned by the demand TSHR before the PF slot is released; downstream backpressure
cannot lose it. An in-flight PF's same-PA demand waits in the existing REQ RBE
and can consume the completed PF line. If that PF was dropped, demand takes the
ordinary miss path instead. Other demand opcodes invalidate a matching PF copy
and retain their existing L2 behavior.

The buffer observes accepted slice RXSNP requests. It invalidates matching
lines for the same to-invalid set used by L2VPipeSNP: SnpUnique,
SnpPreferUnique, SnpCleanInvalid, SnpMakeInvalid, SnpUniqueStash,
SnpMakeInvalidStash, SnpUniqueFwd and SnpPreferUniqueFwd. The CHI SNP address
already omits three bits, so its buffer key is `RXSNP.Addr >> 3`. Downgrading
snoops retain data/valid and clear unique, including in a same-edge demand
snapshot. Every snoop still goes through the original L2 path;
the buffer generates no snoop response or backpressure. Same-cycle invalidation
wins over lookup and same-PA fill. TSHR also records accepted invalidating and
downgrading snoops during a bypass refill and qualifies its eventual fill.

PBOP/VBOP/CDP algorithm modules and demand training predicates are unchanged.
A PF hit remains an L2 miss for training. PF source/depth travel with the
buffered data so existing CDP data scans can observe it, including the existing
special case for demand queued behind a CDP prefetch. Clean U/S provenance is
stored as one bit; the buffer has no dirty or writeback path.

Replacement can discard UC as well as SC: L2TSHR accepts only clean UC/SC
ReadClean data, and the buffer never acquires dirty responsibility or serves
an upstream client without transferring the line out. The bypass does not
allocate an ordinary L2 Directory entry. Clean UC has a current backing copy;
when the HN retains dirty responsibility it returns SC instead. A stale HN
snoop-filter entry can cause a later snoop to the RN that discarded the clean
copy; the existing Directory-miss snoop response and HN no-data fallback handle
that case. No eviction, writeback or downgrade notification is added.

`TestTop_L2PrefetchBufferReplacement` checks 1- and 3-entry storage boundaries
(select with `--entries=1` or `--entries=3`), including full replacement, released
slot priority, duplicate/cancellation guards, and all existing invalidating and
downgrading snoop classes. `TestL2ReadCleanOpenLLC --rns=3
--remaining=pfbuf-replace` checks real UC eviction followed by a stale-SF snoop
and memory fallback, and replacement of SC while the HN retains dirty data.
These are directed correctness checks, not performance or adoption evidence.

Directed validation outputs follow the repository build/out paths. Compile
using `CCACHE_DISABLE=1 mill --no-server XSCache.testtop.oceanus.compile`, then
run the standalone Apps with `java -cp` using that module's compiled classes
and compile classpath: `oceanus.TestTop_L2PrefetchBufferStorage`,
`oceanus.TestTop_L2PrefetchBufferDemand`, `oceanus.TestTop_L2PrefetchBuffer`,
its `--observe` variant, and `oceanus.TestTop_L2PrefetchBufferLegacy`.

The observation variant checks CDP source/depth and exact line contents,
single merged scans for queued demands, and the existing buffered training
boundary. The top test also holds the demand return stalled across L2 commit.

ReadClean integration scope: the L2 directed environment returns clean UC/SC
responses and checks the exact outgoing opcode. The real L2+OpenLLC replacement
fixture exercises the two coherence cases described above. Directed checks do
not establish general HN compatibility or full protocol compliance. Dirty
pass-through CompData remains rejected.
