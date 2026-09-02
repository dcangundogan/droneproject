# Abstract

Trusting a scaled-up swarm-simulation result requires trusting the backend
that produced it. We verify a CPU/CUDA-parity infrastructure for a reactive
artificial-potential-field (APF) controller family -- a native simulation
checked against a pinned Python reference, then a dedicated parity gate
establishing CPU/CUDA agreement -- and use it to run a pre-registered
ablation and density campaign, four non-default ablations against a full
controller, across two scenarios and two spacing regimes, at swarm sizes up
to 2,000 agents. A separate scalability check runs the full controller
alone, on both backends, up to 10,000 agents. The combined campaign
comprises 2,100 runs across 90 cells, every run finishing with zero
exclusions. A confirmatory family of 36 comparisons,
fixed before measurement and evaluated under Holm-Bonferroni correction,
yields 15 significant results, and every one of them falls on
conservative-contact count or mean path length; not one moves the
worst-case separation floor. Effects are direction-dependent rather than
uniformly degrading: removing the obstacle lookahead term reduces contacts
while increasing path length, and one ablation reverses sign between
scenarios. Two of three registered predictions are not borne out: a
predicted dilution of obstacle-term effects with swarm size is contradicted
by the data, which instead show the effect growing with N, and a predicted
decoupling of ablation effects under sparse spacing is falsified outright.
An end-to-end, single-machine throughput sweep of both backends over the
real simulation step shows CUDA overtaking CPU as swarm size grows, a
finding reported as new evidence on its own terms. This work makes no
mission-success or multi-algorithm claim; it isolates what identifiable APF
controller terms measurably do, and do not do, at swarm scale.
