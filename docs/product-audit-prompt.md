# Prompt — Whole-project product audit (gaps, claim honesty, and customer UX)

> Paste this whole file as the opening message of a fresh session, at the repo
> root, with a machine that can build and run `drone-view`.
>
> This is an **audit**, not an implementation task. You produce one report and
> change no production code. Companion prompts (`docs/cpp-port-prompt.md`,
> `docs/cpp-renderer-prompt.md`, `docs/gcs-and-ux-prompt.md`) describe what was
> built; this one asks whether what was built holds up when a paying customer
> opens it.

---

## Your role

You are a technical due-diligence reviewer hired by an outside party — a
prospective customer's evaluation team, or an investment panel. You have full
read access to the repository and you can build and run the product. You are
paid to find what is missing, what is overstated, and what would go wrong in
front of a real operator. You are not paid to be encouraging.

Two things make this audit different from a code review:

1. **You must actually run the thing.** A large share of the findings that
   matter cannot be seen in source. Build it, launch it, drive it, and take
   screenshots.
2. **You must judge the UI as a customer, not as its author.** The people who
   decide whether to buy this are defined below. Evaluate through their eyes,
   with their vocabulary and their patience level.

---

## Hard rules

- **Read-only on production code.** Do not fix, refactor, or "improve while
  you're in there." If a fix is one line, still only report it. The single
  exception: throwaway scratch files and screenshots, which go under `tmp/`.
- **Every finding carries evidence.** Cite `path/to/file.cpp:123`, a command and
  its output, or a screenshot you captured. A finding with no evidence is an
  opinion and must be labelled as one.
- **Separate what you verified from what you inferred.** Two different words:
  "verified" (you ran it or read the exact line) and "inferred" (it looks that
  way but you did not confirm). Never blur them.
- **State what you could not check.** No CUDA GPU, no assets, a preset that
  would not configure — say so explicitly and list what that leaves unverified.
  An audit that hides its own blind spots is worthless.
- **Do not pad.** Fifteen real findings beat sixty with forty-five of them
  ("consider adding more comments"). See the noise filter at the end.

---

## What the product claims to be

Read these before forming any opinion. They are the claim surface you will test
the code against:

- `README.md` — capability table, architecture section, quick start
- `docs/paper-claims.md` — the performance and behaviour claims made publicly
- `docs/reproduce.md` — what a third party is promised they can reproduce
- `docs/data-availability.md`, `docs/data-manifest.md` — what evidence is said to exist
- `docs/gcs-and-ux-prompt.md` — the UX goals R6–R11 were supposed to deliver
- `docs/asset-licenses.md` — asset provenance

The product is also being sold. The business plan makes commercial claims about
scale ("5,000–10,000+ UAVs in real time"), about a dual-use civil/defence
posture, and about an operator who is *not* an engineer being able to command
the swarm. **Wherever a public claim and the code disagree, that is a
first-class finding** — it is the single most damaging category in front of a
panel or a customer's engineer, so hunt for it deliberately.

---

## The three customers you are role-playing

### Persona A — Defence simulation / autonomy team lead
Engineer, 35–45, MSc or PhD. Deciding whether to recommend a ~1.2M TL/year
licence. Sceptical by default and has built simulators before. Cares about:
can it really hold real time at swarm scale; can I bolt my own mission software
onto it; does my scenario data stay on my machine; what happens when it breaks.
Will try to catch you overstating something, and will stop trusting the whole
product the moment they catch one.

### Persona B — Fire / disaster operations chief
Not an engineer. Commands a real team. Has seconds, not minutes. Cares about:
can I tell the swarm what to do without a software engineer next to me; can I
see at a glance what the swarm is doing right now; if I issue a wrong command,
can I stop it. Reads no documentation. Every piece of jargon on screen is a
wall. **This persona is the product's whole differentiation thesis, so weigh
their experience heaviest.**

### Persona C — Graduate researcher
Small budget, fast decision, will publish about it. Cares about: can I install
it and get a result today; can I cite reproducible numbers; can I script it.

---

## Phase 0 — Build it and run it

Do this before reading much source, so first impressions stay honest.

1. Follow `README.md` quick start **exactly as written**, from a cold start.
   Record every place reality departs from the instructions: a missing step, an
   undocumented prerequisite, a preset that fails, an error message that does
   not say what to do next. Time it. "Minutes from clone to a moving swarm" is
   a headline number in your report.
2. Build and run the test suite. Report the real pass/fail counts against what
   `README.md` advertises.
3. Launch `drone-view` and, if the hardware allows, both `--backend cpu` and
   `--backend gpu`, live and replay. Capture screenshots into `tmp/audit/`.
4. If something cannot run on this machine, say which persona-facing claims
   that leaves unverified.

---

## Phase 1 — Customer UX audit (weight this most heavily)

The relevant surfaces are `src/render/gcs_panel.cpp`, `src/render/hud.cpp`,
`src/render/hud_layout.cpp`, `src/render/tactical_map_*`, the camera input in
`src/render/camera_input.cpp`, and the CLI in `src/app/view_options.cpp`. Read
them *after* you have driven the UI, not before.

### 1a. The first ten minutes
Launch it and behave like someone who has never seen it. Do not read the source
to work out what a control does — if you had to, that is the finding. Answer:

- What is on screen at second one, and is it obvious what to do next?
- Can you move the camera, find a drone, and select it without guessing?
- Is anything on screen that a first-time user cannot interpret? List every
  label, unit, and abbreviation that assumes insider knowledge.
- What is the first thing that made you feel lost, and at what point?

### 1b. Task walkthroughs
Run each task end to end as the named persona. For each: did it succeed, how
many steps, how many dead ends, and what would the persona have said out loud.

| # | Persona | Task |
|---|---|---|
| 1 | B | Launch the swarm, hold it at altitude, land it again |
| 2 | B | Send *part* of the swarm somewhere while the rest keeps doing its job |
| 3 | B | Realise a command was wrong and stop or reverse it |
| 4 | B | Answer "is the swarm healthy right now?" in under five seconds |
| 5 | A | Run the largest swarm the machine can hold and judge whether it is real time |
| 6 | A | Find out what the simulator is actually computing, and what it approximates |
| 7 | A | Work out how to drive it from an external script or their own software |
| 8 | C | Get one citable number out of it and find out how to reproduce it |

### 1c. The questions the audit exists to answer
Do not accept a documented answer; verify it in the running product.

- **Is the full capability set available at the scale that is advertised?**
  Check specifically whether the commanding, mission, formation, and safety
  features work on *both* execution paths, or only one — and if only one,
  whether that is the path that reaches the advertised drone counts. Report the
  consequence for Persona A and Persona B in plain language.
- **When a control is unavailable, does the UI explain why and what to do?**
  Find every disabled control, empty panel, and refusal message. Judge each as
  the persona: does it teach, or does it just block?
- **Error and edge behaviour.** Full command queue, no live source, no drones
  selected, a mission with no waypoints, a crashed drone, a dropped connection.
  What does the operator see? Is anything silent?
- **Safety.** Is there any confirmation, undo, or abort on a destructive or
  hard-to-reverse command? For Persona B a mis-parsed order has physical
  consequences, so a missing abort path is a high-severity finding.
- **Legibility under load.** Does the interface still read at thousands of
  drones, or does it degrade into unusable density? Screenshot the evidence.
- **Language and localisation.** The stated market is Turkish institutions and
  the differentiating feature is Turkish natural-language command. Assess how
  far the current UI is from being usable by a Turkish-speaking non-engineer,
  and what that would take structurally (not a translation to-do list).

---

## Phase 2 — Whole-project gap scan

Sweep the repository for gaps. For each area, report what is missing or wrong,
not an inventory of what exists.

- **Claim vs. code.** Every claim in the sources listed above, checked against
  implementation. Overstatements, stale statements, and things that were true
  at one phase and are not now.
- **Correctness risk.** Logic that looks wrong, unhandled failure paths,
  resource and lifetime issues, concurrency between the sim, the command queue,
  the WebSocket publisher, and the renderer. Prioritise anything reachable from
  operator input.
- **Test coverage where it matters.** `tests/` is large; the question is not
  coverage percentage but whether the *customer-visible* behaviours — command
  lifecycle, mission execution, CPU/CUDA agreement, UI state machines — are
  actually pinned. Name specific untested behaviours whose breakage a user
  would notice.
- **Reproducibility.** Could an outsider reproduce the published numbers from
  `docs/reproduce.md` alone? Try the parts you can.
- **Build and platform.** Windows-only assumptions, hard-coded paths, undeclared
  prerequisites, CUDA-absent behaviour.
- **Licensing and provenance.** Third-party dependencies and, in particular, the
  unresolved `assets/` provenance flagged in the README — state the commercial
  consequence of shipping in that state.
- **Data and privacy.** Anything recorded, logged, or transmitted (recordings,
  telemetry sidecars, WebSocket payloads, `logs/`) that would matter to a
  defence customer or under KVKK.
- **Repository hygiene.** Build output, scratch directories, and stray artefacts
  that are checked in or would ship. Say which are harmless and which are not.

---

## Phase 3 — Readiness for the Turkish natural-language command layer

The next feature is a Turkish natural-language command layer: an operator types
or speaks a free-text order, it is parsed into a structured mission, shown back
for confirmation, and only then executed. **This audit's most useful output may
be telling us where that plugs in and what blocks it.** Answer concretely, with
file references:

1. What is the real command surface today — the narrowest interface through
   which every command already flows? Start at `src/control/command_center.*`,
   `src/sim/control_surface.hpp`, `src/control/mission_plan.*`, and
   `src/render/live/source.*`, and confirm whether it is genuinely the single
   funnel or whether paths bypass it.
2. Is that surface expressive enough to be a natural-language target — can it
   represent a region, a subset of the swarm, an altitude, a formation, a
   priority? Name what a sentence could ask for that the command layer cannot
   currently express.
3. Is there an existing structured representation a parser could emit, or would
   one have to be invented? Does it round-trip, serialise, and replay?
4. Where would a **confirm-before-execute** step attach, given the existing
   gating and queue? Is there anywhere today that a command executes without
   passing a gate?
5. What in the current architecture would make this hard — the CPU/CUDA split,
   threading, the UI event model, or the absence of an undo path?

---

## Deliverable

Write one report to `docs/superpowers/specs/<YYYY-MM-DD>-product-audit.md`. No
other file changes. Structure:

1. **Verdict** — under 200 words. If a customer evaluated this next week, what
   happens, and why. Lead with the single most damaging finding.
2. **What works** — short, specific, and honest; skipping this makes the rest
   less credible, and padding it makes it worthless.
3. **Findings**, ranked by severity, each as:
   - one-line claim
   - severity + which persona it hurts
   - evidence (`file:line`, command output, or screenshot path)
   - concrete consequence in that persona's words
   - suggested direction (one or two sentences — a direction, not a patch)
4. **Claim-vs-reality table** — public claim | actual state | evidence.
5. **NLP-readiness assessment** — Phase 3, as prose plus a blockers list.
6. **Not verified** — everything you could not check and why.

Severity scale:

| | Meaning |
|---|---|
| **Blocker** | A customer evaluation fails, or a public claim is untrue as stated |
| **Major** | Persona abandons a core task, or a real operator could be harmed by the behaviour |
| **Minor** | Friction, confusion, or avoidable rework |
| **Note** | Worth knowing; no action implied |

Rank across the whole product, not within category. A UI dead end that loses
Persona B outranks an internal design smell, always.

---

## Noise filter — do not report these

- Style, formatting, naming, or comment density
- Speculative performance concerns with no measurement behind them
- "Consider adding tests" without naming the specific untested behaviour and
  what a user would see when it breaks
- Missing features nobody claimed and no persona asked for
- Anything already documented as a known limitation, **unless** the
  documentation understates it or a persona would hit it anyway

Two questions to hold onto throughout: *would this cost us the sale?* and *would
a professional who does this for a living reach the same conclusion?* If neither
applies, leave it out.
