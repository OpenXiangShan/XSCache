# L2 F-POP experiment selectors

`L2Param.fpopExperiment` is an elaboration option, not a CSR. Zero retains the
original `l2pf_controlMode` Constantin policy. The other modes pin F-POP on,
independent of the runtime file, so comparisons must use matching builds.

| Value | Policy |
| --- | --- |
| 1 | Reference, existing F-POP state machine |
| 2 | Level-Off, probe every sixteenth consumed closed candidate |
| 3 | As 2, subtract no RequestBuffer hold cost for VBOP and PBOP |
| 4 | As 3, add local shadow tracking and rescue to StashOnceShared |
| 5 | As 4, at least 64 L2 clocks between rescue admissions per core |

Sources start at level 2. At each 256-training-event boundary, update by the
sign of PE after four slice handshakes, four prefetch refills and a nonzero
latency estimate; otherwise retain evidence. Levels 2 and 3 admit to L2.
Keep candidate generation alive even when closed, and consume rejected
candidates before the per-bank queue. NL and unknown sources bypass the gate.
The no-wait option does not change real request latency or MSHR charges.

Shadow uses a 1024-slot, direct-mapped holdout of approximately 1/8 of physical
lines. The first observable CPU training event counts positive only for a load
miss aged [512,8192) clocks. This is not a complete CPU reference stream:
ordinary hits can be absent, mergeA trains as hit, and this block does not
perform an independent MSHR lookup. One rejected port wins per cycle. Conflicts
censor immature entries; scan one slot per clock to retire mature entries.
Admit non-holdout candidates with >=16 observations and >=1/8 positives in
the most recent 64 retirements per source. Clear stale history after 32 idle
epochs. The native Stash input wins collisions and the existing queue and CHI
backpressure still apply. `shadow_stash` counts admission, not DDR reads.
The hash, arbitration and timing are RTL approximations, not a cycle-identical
reproduction of gem5. Area, RAM mapping and timing require separate evaluation.
