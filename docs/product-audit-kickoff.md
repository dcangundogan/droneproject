# Kickoff — run the product audit

> Paste this as the opening message of a fresh session at the repo root.
> It is the driver for `docs/product-audit-prompt.md`; that file is the brief,
> this one is how to execute it here.

---

Read `docs/product-audit-prompt.md` in full, then carry it out on this
repository. It defines your role, the three customer personas, the four phases,
the report format, and the severity scale. Follow it as written — this message
only adds environment facts and operating rules.

Do not summarise the brief back to me. Start working.

## Environment

Windows, PowerShell. Build presets are checked in; list them with
`cmake --list-presets` and `ctest --list-presets`.

```powershell
cmake --preset dev
cmake --build --preset dev
ctest --preset dev --output-on-failure
```

`windows-cuda` is the CUDA release preset and `windows-msvc` the CPU-only
release preset. Binaries land under `out\build\<preset>\Release\`:
`drone-view.exe` (renderer + Ground Control Station, `G` opens the GCS) and
`drone-sim.exe` (headless, WebSocket on `ws://localhost:8767`). `README.md`
has the exact invocations under **Run** — use those, and treat any place they
fail as a Phase 0 finding rather than something to work around silently.

Git LFS supplies terrain, sky, drone, and obstacle assets. If they are missing
the renderer will not represent what a customer sees; say so instead of judging
the visuals.

If this machine has no CUDA GPU: do the whole audit on the CPU path, and in the
**Not verified** section list precisely which persona-facing claims that leaves
unchecked. Do not infer CUDA behaviour from CPU behaviour.

## Operating rules

- **Read-only on production code.** No edits, no fixes, no "while I was in
  there". Nothing is committed and no branch is created.
- Scratch files, logs, and screenshots go in `tmp\audit\`. That directory is
  untracked — leave it that way.
- Run the product before reading much source. Phase 0 exists so your first
  impressions are a real user's, not an author's.
- Screenshots are evidence: capture the moment a persona would be confused or
  blocked, and reference the file path in the finding.
- Prefer the running product over the documentation as your source of truth.
  Where they disagree, that disagreement is itself a finding.

## Checkpoint

Stop and tell me only if **Phase 0 cannot complete** — the build fails, the
renderer will not launch, or assets are missing — with what you tried and what
you saw. Otherwise work straight through Phases 1–3 without checking in, and
deliver the report.

## Done means

- `docs/superpowers/specs/<YYYY-MM-DD>-product-audit.md` exists, in the
  structure the brief specifies, with the verdict first.
- Findings ranked across the whole product, each carrying evidence.
- The claim-vs-reality table is filled from `README.md`, `docs/paper-claims.md`,
  `docs/reproduce.md`, and `docs/data-availability.md`.
- Phase 3 answers all five natural-language-readiness questions with file
  references, ending in a blockers list.
- **Not verified** is honest and specific.
- No tracked file other than the report has changed. Confirm with
  `git status --short` in your closing message.

Then give me, in chat, the verdict paragraph and the top five findings. Nothing
else — I will read the report for the rest.
