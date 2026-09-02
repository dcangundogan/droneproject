# P5 data manifest

Binds every committed evidence CSV under `docs/evidence/` to a SHA-256, a
byte count, and the manuscript table, figure or evidence record that
consumes it. This is Task 6 of the P5 publication-package plan: the Day 7
acceptance checklist requires that every number in the manuscript trace to
a hashed CSV, and this document is that trace.

- **Generated:** 2026-09-01, against `p5-publication` at commit `92d6ff3`.
  **Re-verified** after the manuscript was written: the file *count* below
  moved from 4,279 to 4,280 (16 `.md` to 17) because a later commit added
  `docs/evidence/p5-release.md`. Every SHA-256, byte count and row count in
  Sections 3 and 4 was recomputed at that point and is unchanged.
- **Scope:** every file `git ls-files` reports under `docs/evidence/`, not
  everything that happens to sit on disk there. A file that is not tracked
  by git is not evidence, per the Task 6 brief.
- **The manuscript exists** (`paper/manuscript/`, written by Tasks 9-13),
  so the `Consumer` column below is filled in against it rather than against
  what was available when this document was first drafted. Each row names
  the manuscript table (by its LaTeX label, e.g. `tab:block-a`) and/or
  figure that reads that CSV. Where no manuscript table or figure reads it,
  the row says **"Not consumed by the manuscript"** explicitly and names the
  `docs/evidence/*.md` record that cites it instead — that is a statement
  about this manuscript, not a judgement that the file is unimportant. Table
  labels are used in preference to printed table numbers because the numbers
  shift whenever a table is added or moved; `\label{tab:...}` does not.
- **Hashing method:** every hash below was computed directly from the
  working tree with `hashlib.sha256(path.read_bytes()).hexdigest()`,
  never copied from another document. Section 6 gives the exact
  regeneration script and states how it was re-verified before commit.

## 1. Enumeration

```
git ls-files docs/evidence/ | wc -l         # 4,280 tracked files
git ls-files docs/evidence/ | grep -c '\.csv$'   # 73 committed CSVs
```

The 4,280 tracked files break down as 2,134 `.log`, 2,040 `.json`, 73
`.csv`, 17 `.md`, 15 `.png`, and 1 `.sha256` sidecar. Only the CSVs carry
manuscript numbers directly, so they are what this manifest hashes
row-by-row; the `.log`/`.json`/`.png` files are per-run sidecars
(`stderr.log`, `metrics.csv.metadata.json`, acceptance screenshots) that
exist as supporting provenance for the CSVs and claims below but are not
individually catalogued here.

## 2. Figures and their committed sources

`paper/tools/p5_figures.py` declares eight figures, each restricted at
build time to committed, git-tracked CSVs under `docs/evidence/`
(`require_committed_source`, `require_csv_sources`). This is the complete
manuscript-figure-to-CSV mapping; a ninth figure, `architecture.pdf`, is a
hand-drawn TikZ diagram with no CSV source at all. Per-CSV detail, hashes
and the manuscript table each CSV feeds are in Section 3.

| Figure | Sources |
|---|---|
| `f1-scalability.pdf` | `p4-aggregate/block-a/cell-summary.csv` |
| `f2-ablation-distributions.pdf` | `p4-aggregate/block-b/run-outcomes.csv` |
| `f3-density-contrast.pdf` | `p4-aggregate/block-b/run-outcomes.csv`, `p4-aggregate/block-c/run-outcomes.csv` |
| `f4-confirmatory-forest.pdf` | `p4-aggregate/campaign/contrasts.csv` |
| `f5-dilution-with-n.pdf` | `p4-aggregate/block-b/contrasts.csv` |
| `f6-throughput.pdf` | `p5-raw/throughput/end-to-end-grid.csv`, `p5-raw/throughput/end-to-end-all-pairs.csv` |
| `f7-rtf.pdf` | `p5-raw/throughput/end-to-end-grid.csv`, `p5-raw/throughput/end-to-end-all-pairs.csv` |
| `f8-telemetry.pdf` | `p4-raw/block-d/telemetry-on/index.csv`, `p4-raw/block-d/telemetry-off/index.csv` |

Paths above are relative to `docs/evidence/`. Full paths, hashes and byte
counts are in Section 3.

## 3. Every committed evidence CSV

73 files, grouped by evidence tree. `Rows` is data rows excluding the
header line, counted directly from each file. `Consumer` names the
manuscript table (by `\label`) and/or figure that reads the CSV; where no
manuscript table or figure reads it, the cell says so outright and names
the `docs/evidence/*.md` record that cites it in prose instead. Of the 73:
**24** are read by a manuscript table, figure or Limitations item; **4**
(the P3 per-N parity CSVs) back a statement in the Architecture section
without any number being quoted from them; and the remaining **45** are
calibration blocks, raw indexes, indirection manifests and earlier
acceptance cells that this manuscript does not quote at all.

### 3.1 P4 aggregate — `docs/evidence/p4-aggregate/`

Reduced tables computed by `paper/tools/p4_statistics.py` from the raw
per-run indexes. `cell-summary.csv` and `contrasts.csv` back the five P4
figures listed in Section 2, and several also feed manuscript tables
directly; the remaining files back text-cited counts in
`docs/evidence/p4-ablation-campaign.md` (excluded-run counts, coverage,
calibration numbers) that this manuscript does not quote.

| Path | SHA-256 | Bytes | Rows (excl. header) | Consumer |
|---|---|---:|---:|---|
| `docs/evidence/p4-aggregate/block-0/cell-summary.csv` | `1948153E063D6DB1720786A01FA4FF38E8DF8A2E6ECDAB75DCF5A2A747BD0B17` | 12,186 | 96 | Not consumed by the manuscript — Block 0 calibration aggregate; text-cited in p4-ablation-campaign.md only |
| `docs/evidence/p4-aggregate/block-0/contrasts.csv` | `57E86E17B608A1C684B1B5C6CC0407BF726F1599054C333F440D7FBDD9AA5FAB` | 6,724 | 36 | Not consumed by the manuscript — Block 0 calibration aggregate; text-cited in p4-ablation-campaign.md only |
| `docs/evidence/p4-aggregate/block-0/excluded-runs.csv` | `F65EA53F0914C213318E7B2E0512294C1A217365E983BF100AC07F78307BF5C0` | 159 | 0 | Not consumed by the manuscript — Block 0 calibration aggregate; text-cited in p4-ablation-campaign.md only |
| `docs/evidence/p4-aggregate/block-0/run-outcomes.csv` | `F7F1EE415F1C583558099B42B0F57FABC1560ADA908E84E7705988D73BF58716` | 2,872 | 12 | Not consumed by the manuscript — Block 0 calibration aggregate; text-cited in p4-ablation-campaign.md only |
| `docs/evidence/p4-aggregate/block-0b/cell-summary.csv` | `97248A9C490082C7CE7A2E26C4D229848864C5BDD7024D7BE5CF689F56810E68` | 10,682 | 80 | Not consumed by the manuscript — Block 0b calibration aggregate; text-cited in p4-ablation-campaign.md only |
| `docs/evidence/p4-aggregate/block-0b/contrasts.csv` | `57E86E17B608A1C684B1B5C6CC0407BF726F1599054C333F440D7FBDD9AA5FAB` | 6,724 | 36 | Not consumed by the manuscript — Block 0b calibration aggregate; text-cited in p4-ablation-campaign.md only |
| `docs/evidence/p4-aggregate/block-0b/excluded-runs.csv` | `F65EA53F0914C213318E7B2E0512294C1A217365E983BF100AC07F78307BF5C0` | 159 | 0 | Not consumed by the manuscript — Block 0b calibration aggregate; text-cited in p4-ablation-campaign.md only |
| `docs/evidence/p4-aggregate/block-0b/run-outcomes.csv` | `448784E249D3080EA0C114DE9F77F46422FB462F35300425C8A6F124A2EB1278` | 2,554 | 10 | Not consumed by the manuscript — Block 0b calibration aggregate; text-cited in p4-ablation-campaign.md only |
| `docs/evidence/p4-aggregate/block-a/cell-summary.csv` | `83D54050A36E306DCEA1944B88819BDD38E4C7E902A0B4A9E21CE94AD416A47D` | 12,010 | 80 | Manuscript Table `tab:block-a` (Block A scalability means and CIs) and Table `tab:repeats` (attempted/included); Figure `f1-scalability.pdf` |
| `docs/evidence/p4-aggregate/block-a/contrasts.csv` | `3B2D967C38CCBF05A89617B8B7D0F2B8F1DA2BE4DA8D168E1458B5D7C3EC01A6` | 15,558 | 96 | Not consumed by the manuscript — Block A contrasts; text-cited in p4-ablation-campaign.md only |
| `docs/evidence/p4-aggregate/block-a/excluded-runs.csv` | `F65EA53F0914C213318E7B2E0512294C1A217365E983BF100AC07F78307BF5C0` | 159 | 0 | Manuscript Table `tab:repeats` and Results §"Scale and coverage" (zero exclusions) |
| `docs/evidence/p4-aggregate/block-a/run-outcomes.csv` | `2B89DA94BF35DBE238E49D593B2857E91AD33BA52ABA6F1AFB9B900ADC8503A3` | 22,143 | 100 | Not consumed by the manuscript — Block A per-run outcomes; text-cited in p4-ablation-campaign.md only |
| `docs/evidence/p4-aggregate/block-b/cell-summary.csv` | `AB4CFF9382D6EFC6181ECE794BA75D2A3F5B44128BAA76870F47BB7E07168996` | 50,371 | 320 | Manuscript Table `tab:repeats` (attempted/included) |
| `docs/evidence/p4-aggregate/block-b/contrasts.csv` | `623634D08434BEA88CFF307BBA8F9AA39E9D615E9228D06D24F4F558CF81A980` | 99,710 | 352 | Manuscript Table `tab:density` and Table `tab:dilution`; Figure `f5-dilution-with-n.pdf` |
| `docs/evidence/p4-aggregate/block-b/excluded-runs.csv` | `F65EA53F0914C213318E7B2E0512294C1A217365E983BF100AC07F78307BF5C0` | 159 | 0 | Manuscript Table `tab:repeats` and Results §"Scale and coverage" (zero exclusions) |
| `docs/evidence/p4-aggregate/block-b/run-outcomes.csv` | `24E9582F22177B4C67508C9D82CDA01CD4390AFD14D20CE7A03F2ECDD01EA014` | 268,507 | 1,200 | Figures `f2-ablation-distributions.pdf`, `f3-density-contrast.pdf` |
| `docs/evidence/p4-aggregate/block-c/cell-summary.csv` | `4B76B5382380897D41D1499A4D5DC2C7215A0BB13527BB7B545894A15B4CACF9` | 26,202 | 160 | Manuscript Table `tab:repeats` (attempted/included) |
| `docs/evidence/p4-aggregate/block-c/contrasts.csv` | `2F925A1B20A648C54A583AB0BF910E32D316D09D0100CA4F39DC73C58B111EE7` | 51,332 | 224 | Manuscript Table `tab:density` |
| `docs/evidence/p4-aggregate/block-c/excluded-runs.csv` | `F65EA53F0914C213318E7B2E0512294C1A217365E983BF100AC07F78307BF5C0` | 159 | 0 | Manuscript Table `tab:repeats` and Results §"Scale and coverage" (zero exclusions) |
| `docs/evidence/p4-aggregate/block-c/run-outcomes.csv` | `BA12AAF7CA5CAABA00EC51F46054BF61930E4B46539A4792FD7E5629032070A8` | 137,359 | 600 | Figure `f3-density-contrast.pdf` |
| `docs/evidence/p4-aggregate/block-d/cell-summary.csv` | `552DA5B26E4C7ABB223FDBB6FE475EFA16A21DCED9CFCFCE9FBF2FA7E5A9CA90` | 17,994 | 160 | Manuscript Table `tab:repeats` (attempted/included) |
| `docs/evidence/p4-aggregate/block-d/contrasts.csv` | `3B2D967C38CCBF05A89617B8B7D0F2B8F1DA2BE4DA8D168E1458B5D7C3EC01A6` | 15,558 | 96 | Not consumed by the manuscript — Block D contrasts; text-cited in p4-ablation-campaign.md only |
| `docs/evidence/p4-aggregate/block-d/excluded-runs.csv` | `F65EA53F0914C213318E7B2E0512294C1A217365E983BF100AC07F78307BF5C0` | 159 | 0 | Manuscript Table `tab:repeats` and Results §"Scale and coverage" (zero exclusions) |
| `docs/evidence/p4-aggregate/block-d/run-outcomes.csv` | `C74D6698F454F05390EC71E337A403B429CBBAFBA9412C68D37D9B48BA001E4B` | 42,287 | 200 | Not consumed by the manuscript — carries outcomes and coverage only, never per-run wall time, so Table `tab:telemetry-cost` and Figure `f8-telemetry.pdf` read the raw Block D indexes instead |
| `docs/evidence/p4-aggregate/campaign/cell-summary.csv` | `2BF2019AABBC1ED074F430211528ACEC97F928858F54383A45F8776CA8D77257` | 105,710 | 720 | Manuscript Table `tab:repeats` (attempted/included) and Results §"Scale and coverage" (2,100 runs / 90 cells) |
| `docs/evidence/p4-aggregate/campaign/contrasts.csv` | `EE9371B543761A40A7AD429E54F11B8AE809C28B21454035CCD0715EB5C96F37` | 135,484 | 480 | Manuscript Table `tab:confirmatory` (the 36-comparison confirmatory family); Figure `f4-confirmatory-forest.pdf` |
| `docs/evidence/p4-aggregate/campaign/excluded-runs.csv` | `F65EA53F0914C213318E7B2E0512294C1A217365E983BF100AC07F78307BF5C0` | 159 | 0 | Manuscript Table `tab:repeats` and Results §"Scale and coverage" (zero exclusions) |
| `docs/evidence/p4-aggregate/campaign/run-outcomes.csv` | `4E8CE95B0059A1CBD76127C325800B5A7DC4949BA681705DC1A77CC2974094EB` | 469,219 | 2,100 | Not consumed by the manuscript — combined per-run outcomes; text-cited in p4-ablation-campaign.md only |

### 3.2 P4 raw — `docs/evidence/p4-raw/`

Per-block indexes, the eight raw-manifest indirection files (hashed again
in Section 4), the two P4 Block D CPU-only benchmark CSVs, and Block E's
four directly committed parity CSVs.

| Path | SHA-256 | Bytes | Rows (excl. header) | Consumer |
|---|---|---:|---:|---|
| `docs/evidence/p4-raw/block-0/index.csv` | `8561DF1F7D7B97538340502FC3524646FB3DD9495FDCC44E076B62BCDC3CE2C2` | 6,816 | 12 | Not consumed by the manuscript — raw per-run index feeding `p4_statistics.py` (Section 4) |
| `docs/evidence/p4-raw/block-0/raw-manifest.csv` | `E6AF36C9CCD6B62CF106031ACB0F93A4961ABCAFB3B18563F4DA6DEC7FF08BC9` | 2,093 | 12 | Not consumed by the manuscript — Section 4 indirection manifest for uncommitted per-run `metrics.csv` files |
| `docs/evidence/p4-raw/block-0b/index.csv` | `7A47DE280D8E2A2DA555D3DAE4F6409801E12678626A058D1CA69BCBFD5959F9` | 5,866 | 10 | Not consumed by the manuscript — raw per-run index feeding `p4_statistics.py` (Section 4) |
| `docs/evidence/p4-raw/block-0b/raw-manifest.csv` | `9717F9DC762B7FC2A26D515522DD2BB53C3466B6E53961210787B84F1B3D4AF3` | 1,779 | 10 | Not consumed by the manuscript — Section 4 indirection manifest for uncommitted per-run `metrics.csv` files |
| `docs/evidence/p4-raw/block-a/index.csv` | `95C1BD23D4EA746FC9DAFACEC6FB45D95D10ECA5BF56E0C47CB767CD643BCAAF` | 56,207 | 100 | Not consumed by the manuscript — raw per-run index feeding `p4_statistics.py` (Section 4) |
| `docs/evidence/p4-raw/block-a/raw-manifest.csv` | `F0E1D8BB0462DEAA7AD0CED40303C55E47BE0BF6AC03451611DA176C34892CBB` | 17,511 | 100 | Not consumed by the manuscript — Section 4 indirection manifest for uncommitted per-run `metrics.csv` files |
| `docs/evidence/p4-raw/block-b/index.csv` | `1C2DFB9CA3858E643A9E51ADBDCC99FB38B155646569AC7CA47E8DD4A2109D32` | 701,683 | 1,200 | Not consumed by the manuscript — raw per-run index feeding `p4_statistics.py` (Section 4) |
| `docs/evidence/p4-raw/block-b/raw-manifest.csv` | `EEF45CCE43673121144AD4EB009511B6ADE166A3F6AF4120F5872011D9BB9E8F` | 215,671 | 1,200 | Not consumed by the manuscript — Section 4 indirection manifest for uncommitted per-run `metrics.csv` files |
| `docs/evidence/p4-raw/block-c/index.csv` | `38E2E24E71D2607202B2619BEA017A75EF5C7703816E5CE4C057F0B590FAC7F6` | 351,808 | 600 | Not consumed by the manuscript — raw per-run index feeding `p4_statistics.py` (Section 4) |
| `docs/evidence/p4-raw/block-c/raw-manifest.csv` | `6F43645933712B99A991B3FD1826D40BC37E2A6B656891368D6F63A91AA95F9F` | 107,251 | 600 | Not consumed by the manuscript — Section 4 indirection manifest for uncommitted per-run `metrics.csv` files |
| `docs/evidence/p4-raw/block-d/benchmark/end-to-end-all-pairs.csv` | `35E8CDA65B83D39D8853D6CBF7DDFCD7EA17BEAE531F357A883155793657B8C1` | 8,092 | 48 | Manuscript Limitations, the CPU-arm-drift item (P4 8.852 → P5 11.5756 ms/step at all-pairs N=2,000, +30.8%), via p5-throughput.md "CPU arm vs. P4 Block D" — no table or figure; superseded as throughput evidence by the P5 sweep (C12) |
| `docs/evidence/p4-raw/block-d/benchmark/end-to-end-grid.csv` | `E02308B01497C3281FF9C9604A07495915AEA20C29B43F43C3489AA11EFC5F3B` | 9,821 | 60 | Manuscript Limitations, the CPU-arm-drift item (grid arm of the same P4-vs-P5 comparison, −17.7% to +13.4%) — no table or figure; superseded as throughput evidence by the P5 sweep (C12) |
| `docs/evidence/p4-raw/block-d/telemetry-off/index.csv` | `B56B7EF3B127E575885C68B6A950D461FDC193E59F5F36ED3688EF53A7A94730` | 43,650 | 100 | Manuscript Table `tab:telemetry-cost`; Figure `f8-telemetry.pdf` |
| `docs/evidence/p4-raw/block-d/telemetry-off/raw-manifest.csv` | `E898299E713CC6388D1E811E4191A853D5CEF45DD344430FF16222B9453D7201` | 31 | 0 | Not consumed by the manuscript — Section 4; lists zero CSVs by design (telemetry disabled writes no `metrics.csv`) |
| `docs/evidence/p4-raw/block-d/telemetry-on/index.csv` | `312C9CCB35598F7B6F12A0428609A56655A8FF474F5CCEF49E779D3571A02C2F` | 54,997 | 100 | Manuscript Table `tab:telemetry-cost`; Figure `f8-telemetry.pdf` |
| `docs/evidence/p4-raw/block-d/telemetry-on/raw-manifest.csv` | `F76F4D0FA5112F003EE2BDA440BFEE78F63E849D1121E1F8D4C680211D77784E` | 17,111 | 100 | Not consumed by the manuscript — Section 4 indirection manifest for uncommitted Block D telemetry-on `metrics.csv` files |
| `docs/evidence/p4-raw/block-e/apf-naive/parity.csv` | `AE5EB6DDC59700324F250529373ACC3E61E5EE6AD2FAD07BE11A381982B86E24` | 3,070 | 8 | Not consumed by the manuscript as a number — Block E CPU/CUDA ablation parity gate (`apf-naive`), cited in Methodology as a pass/fail result only |
| `docs/evidence/p4-raw/block-e/apf-no-closing-rate/parity.csv` | `BF0F7D7832135C9DF47FBD8059F4360724ED26C29373F0F50EFB4343CED285BE` | 2,978 | 8 | Not consumed by the manuscript as a number — Block E CPU/CUDA ablation parity gate (`apf-no-closing-rate`), cited in Methodology as a pass/fail result only |
| `docs/evidence/p4-raw/block-e/apf-no-lookahead/parity.csv` | `45774AB04F43D49D80AF48ECFD99043C846FF860543A8134E00BC38D6E5833A0` | 3,026 | 8 | Not consumed by the manuscript as a number — Block E CPU/CUDA ablation parity gate (`apf-no-lookahead`), cited in Methodology as a pass/fail result only |
| `docs/evidence/p4-raw/block-e/apf-no-tangent/parity.csv` | `1ED44F04ADCD4ACBCBB627FC8A7AB32135DE9D66DB5735A8971AB17939393435` | 2,927 | 8 | Not consumed by the manuscript as a number — Block E CPU/CUDA ablation parity gate (`apf-no-tangent`), cited in Methodology as a pass/fail result only |

### 3.3 P5 raw — `docs/evidence/p5-raw/throughput/`

The two end-to-end throughput sweeps that back figures f6 and f7, plus
their own raw-manifest.

| Path | SHA-256 | Bytes | Rows (excl. header) | Consumer |
|---|---|---:|---:|---|
| `docs/evidence/p5-raw/throughput/end-to-end-all-pairs.csv` | `07D0777DE0304EDF51FE2DF9AE1F081C3061E68C88F3B07D2A449D893135B7CA` | 14,622 | 88 | Manuscript Table `tab:throughput-allpairs`; Figures `f6-throughput.pdf`, `f7-rtf.pdf` |
| `docs/evidence/p5-raw/throughput/end-to-end-grid.csv` | `E597E011CE52012B6A5ED66748CE5F13F7DF23F75E9F2C562E3F8258E67FAF93` | 17,689 | 110 | Manuscript Table `tab:throughput-grid`; Figures `f6-throughput.pdf`, `f7-rtf.pdf` |
| `docs/evidence/p5-raw/throughput/raw-manifest.csv` | `096D9D4AD1625830E6D7AD829C87D2D70244781B74EAC078A8BD150DC3D89321` | 241 | 2 | Not consumed by the manuscript — Section 4 self-manifest for the 2 CSVs above (both already committed; no uncommitted bulk in this tree) |

### 3.4 P3 — CUDA/CPU parity

Per-N parity CSVs backing claim C5, plus the divergence forecast.

| Path | SHA-256 | Bytes | Rows (excl. header) | Consumer |
|---|---|---:|---:|---|
| `docs/evidence/p3-divergence-forecast.csv` | `8D13298A4333B301D22561A27D591CC8C75E4690D3663781808B2E117AE7E8DE` | 438 | 4 | Manuscript Limitations, the `not_estimable`-forecast item (claim C5) — no table or figure |
| `docs/evidence/p3-raw/n-100/parity.csv` | `92C0A57BF807DC0AF88560115AEA1281F15B18CA75B12A80DC26EABCC764BA6F` | 2,996 | 8 | No manuscript table or figure quotes a number from it — it backs the Architecture section's parity-gate horizon at N=100 (60 s, claim C5) and is one of the two source cells of the divergence forecast above |
| `docs/evidence/p3-raw/n-10000/parity.csv` | `989D0E0BDF2ECC52C2FD636A19A71A09F9F39CC64AB027C0D75CF9C6D99B87FE` | 1,606 | 4 | No manuscript table or figure quotes a number from it — it backs the Architecture section's parity-gate horizon at N=10,000 (2 s, claim C5) |
| `docs/evidence/p3-raw/n-2000/parity.csv` | `614A90308C3CD89ACF2A7028BBEE9069D2AA75CA5D5D7B5F625A20ACE1BE7611` | 2,332 | 6 | No manuscript table or figure quotes a number from it — it backs the Architecture section's parity-gate horizon at N=2,000 (10 s, claim C5) |
| `docs/evidence/p3-raw/n-25/parity.csv` | `95852FA2D4CDAA6EDA05689EF9570BB61213F71ACC6D43CDBEE5AE65A07AD46B` | 2,056 | 8 | No manuscript table or figure quotes a number from it — it backs the Architecture section's parity-gate horizon at N=25 (60 s, claim C5) and is one of the two source cells of the divergence forecast above |

### 3.5 P2 — experiment infrastructure sample

A six-cell runner/aggregation smoke demonstrating the pipeline later used
at scale in P4; not manuscript performance evidence itself.

| Path | SHA-256 | Bytes | Rows (excl. header) | Consumer |
|---|---|---:|---:|---|
| `docs/evidence/p2-sample/aggregate.csv` | `A9FF17F501C775783D2CB7A6F715558442274FFB18F1ABCBD20403D1B84DC732` | 12,031 | 126 | Not consumed by the manuscript — P2 runner/aggregation smoke sample; text-cited in p2-experiment-infrastructure.md |
| `docs/evidence/p2-sample/backend-cpu_n-3_scenario-none_seed-42/metrics.csv` | `7D1F5C1F082DE4792BF3C7AE16F98782875ED83F1350F3D4096B44702FCE421A` | 9,844 | 41 | Not consumed by the manuscript — P2 smoke sample cell N=3, seed 42 |
| `docs/evidence/p2-sample/backend-cpu_n-3_scenario-none_seed-43/metrics.csv` | `D71E8AFA7B9A7BA2EEEA5F607CC692A667F1999B03AC30A133A0339C91A2F0E4` | 9,840 | 41 | Not consumed by the manuscript — P2 smoke sample cell N=3, seed 43 |
| `docs/evidence/p2-sample/backend-cpu_n-3_scenario-none_seed-44/metrics.csv` | `AC11604C14BE0E36DC5F3262CFB0D5684E6CFC8754B5DC5924C10623ABA9EA1B` | 9,886 | 41 | Not consumed by the manuscript — P2 smoke sample cell N=3, seed 44 |
| `docs/evidence/p2-sample/backend-cpu_n-5_scenario-none_seed-42/metrics.csv` | `A9B782EC43E93B9723F7E6CECDC3C3AA9DAC23ECBD61E03C8012AFD2AB7A574B` | 9,832 | 41 | Not consumed by the manuscript — P2 smoke sample cell N=5, seed 42 |
| `docs/evidence/p2-sample/backend-cpu_n-5_scenario-none_seed-43/metrics.csv` | `03E0B39FDA73764D7F7CF96FA921E422BA6F657E6E19107EF919908AEC8C26B7` | 9,846 | 41 | Not consumed by the manuscript — P2 smoke sample cell N=5, seed 43 |
| `docs/evidence/p2-sample/backend-cpu_n-5_scenario-none_seed-44/metrics.csv` | `7AC3FCECA00B5CF5F47AA0A2F99687A3A12F1B9A5341DD0824116FF9793FEA9A` | 9,844 | 41 | Not consumed by the manuscript — P2 smoke sample cell N=5, seed 44 |
| `docs/evidence/p2-sample/index.csv` | `35080DAAE374DD7AB3C86244AD0C6D0F7838E4B8D4F181A8783C992F9B4CAB18` | 4,575 | 6 | Not consumed by the manuscript — index of the six P2 smoke cells above |

### 3.6 Renderer acceptance CSVs (R6–R11) — loose files under `docs/evidence/`

Per-trial renderer profiler CSVs backing claims C4, C7, C8 and the R6–R11
acceptance chain.

| Path | SHA-256 | Bytes | Rows (excl. header) | Consumer |
|---|---|---:|---:|---|
| `docs/evidence/r10-telemetry-cuda-2000.csv` | `366BA215276FB70F4E178D9B4EE5BB8E4FB23E2C5E4C8D595B39A414CA08BEE8` | 127,178 | 6,011 | Manuscript Table `tab:renderer`: C4 row, R10 column (telemetry aggregation, worst of the trial's three aggregation samples, 0.4417 ms; mean 0.4260 ms) and C7 row, R10 baseline (frame p99 0.8966 ms) |
| `docs/evidence/r11-high-cuda-2000.csv` | `B6F6F7F77EBF6557F82684F3F0E29372D8E555FBB26E6D2FB8A5CEF33C96F265` | 127,243 | 6,011 | Manuscript Table `tab:renderer`: C4 row, R11 column (worst of three aggregation samples, 0.5084 ms; mean 0.4643 ms) and C7 row (frame p99 1.0175 ms, +13.48% vs. R10) |
| `docs/evidence/r6-baseline-cuda-2000.csv` | `BF6CC4EC7E2A05C031DBAAED17C9F23E5870A534F96C01C2C507834649828736` | 100,184 | 4,809 | Not consumed by the manuscript — R6 pre-change frame-CPU-p99 baseline, 0.9511 ms; cited in r6-acceptance.md only |
| `docs/evidence/r7-msaa-0-cuda-2000.csv` | `796BA08E03EF6EB730F2C947FBE8BC65CCFB986B882F6703887C4ED4A557698B` | 99,783 | 4,809 | Not consumed by the manuscript — R7 MSAA off cell; cited in r7-acceptance.md only |
| `docs/evidence/r7-msaa-2-cuda-2000.csv` | `5ADE9033B032A4FEB06FE03DE0F3F556F3A8A1BD76A6E9C21641954107E12CB6` | 100,308 | 4,809 | Not consumed by the manuscript — R7 MSAA 2x (default) cell; cited in r7-acceptance.md only |
| `docs/evidence/r7-msaa-4-cuda-2000.csv` | `CD087CE322A37B4BFA898D532510396A62C0993369E3D017FA586C4072C60E28` | 100,585 | 4,809 | Not consumed by the manuscript — R7 MSAA 4x cell; cited in r7-acceptance.md only |
| `docs/evidence/r7-msaa-8-cuda-2000.csv` | `8937B2405113D39823D75BAB6EDF64C2F555D7CAEAF666B1503C94A580AEFDDA` | 100,323 | 4,809 | Not consumed by the manuscript — R7 MSAA 8x cell; cited in r7-acceptance.md only |
| `docs/evidence/r8-gcs-cuda-2000.csv` | `FC873F72688FCC360B99DBEA6BD5C06F066F277B40A102F43C9540F78D41B46E` | 99,931 | 4,809 | Not consumed by the manuscript — R8 GCS-open renderer regression gate (+6.34% vs. R7 2x); cited in r8-acceptance.md only |
| `docs/evidence/r9-map-cuda-2000.csv` | `677F168708C39A97F0B49D7E300A48F44D36BC4EA305104FA1A8247D1FC4C0A0` | 100,173 | 4,809 | Not consumed by the manuscript — R9 tactical-map renderer regression gate (+9.43% vs. R8); cited in r9-acceptance.md only |

**Total: 73 committed CSVs, 4,198,073 bytes (≈4.10 MiB).**

## 4. The raw-manifest indirection layer

The ~2,000 per-run `metrics.csv` files that P4 Blocks A–D and the two
calibration blocks actually wrote are **not** committed — they run to
roughly 442 MB and are deposited with the release rather than the git
history (design record §8.1; this matches the intent behind the ~490 MB
figure in the Task 6 brief, computed here precisely from the manifests
themselves rather than estimated). What *is* committed, for every raw
tree, is a `raw-manifest.csv` carrying the SHA-256, byte count and row
count of every uncommitted file it accounts for. Verifying the campaign
therefore needs nothing outside the repository: hash the manifest against
the table below, then — once the release's per-run files are in hand —
hash each of *those* against its manifest row.

| Manifest | SHA-256 (of the manifest file itself) | Manifest bytes | Files listed | Bytes referenced (uncommitted) |
|---|---|---:|---:|---:|
| `docs/evidence/p4-raw/block-0/raw-manifest.csv` | `E6AF36C9CCD6B62CF106031ACB0F93A4961ABCAFB3B18563F4DA6DEC7FF08BC9` | 2,093 | 12 | 2,729,423 |
| `docs/evidence/p4-raw/block-0b/raw-manifest.csv` | `9717F9DC762B7FC2A26D515522DD2BB53C3466B6E53961210787B84F1B3D4AF3` | 1,779 | 10 | 2,291,512 |
| `docs/evidence/p4-raw/block-a/raw-manifest.csv` | `F0E1D8BB0462DEAA7AD0CED40303C55E47BE0BF6AC03451611DA176C34892CBB` | 17,511 | 100 | 22,909,339 |
| `docs/evidence/p4-raw/block-b/raw-manifest.csv` | `EEF45CCE43673121144AD4EB009511B6ADE166A3F6AF4120F5872011D9BB9E8F` | 215,671 | 1,200 | 274,542,541 |
| `docs/evidence/p4-raw/block-c/raw-manifest.csv` | `6F43645933712B99A991B3FD1826D40BC37E2A6B656891368D6F63A91AA95F9F` | 107,251 | 600 | 137,254,377 |
| `docs/evidence/p4-raw/block-d/telemetry-on/raw-manifest.csv` | `F76F4D0FA5112F003EE2BDA440BFEE78F63E849D1121E1F8D4C680211D77784E` | 17,111 | 100 | 2,092,252 |
| `docs/evidence/p4-raw/block-d/telemetry-off/raw-manifest.csv` | `E898299E713CC6388D1E811E4191A853D5CEF45DD344430FF16222B9453D7201` | 31 | 0 | 0 |
| `docs/evidence/p5-raw/throughput/raw-manifest.csv` | `096D9D4AD1625830E6D7AD829C87D2D70244781B74EAC078A8BD150DC3D89321` | 241 | 2 | 32,311 |
| **Total** | | **361,688** | **2,024** | **441,851,755 (≈442 MB)** |

Notes on this table, stated plainly rather than smoothed over:

- **Block D telemetry-off lists zero files, by design, not by omission.**
  With telemetry disabled the simulator writes no `metrics.csv` sidecar at
  all (captions.md, f8's caption), so those 100 runs are evidenced only by
  their `stderr.log` and the committed `telemetry-off/index.csv` row —
  there is nothing for a manifest to hash. This is why `f8-telemetry.pdf`
  and every Block D mission outcome for the telemetry-off arm is reported
  as `unavailable`, never as zero.
- **The P5 throughput manifest is not indirection for uncommitted bulk
  data** — unlike the P4 manifests, it lists two files that are *both*
  already committed directly in Section 3.3 (`end-to-end-grid.csv`,
  `end-to-end-all-pairs.csv`). It follows the same `raw-manifest.csv`
  schema for consistency across raw trees, but there is no uncommitted
  bulk behind it to deposit with the release.
- **Correction record:** this manifest originally flagged that
  `docs/evidence/p4-ablation-campaign.md` stated "2,100 per-run
  `metrics.csv` files" where summing the manifest row counts above for
  Blocks A–D gives 100 + 1,200 + 600 + 100 (telemetry-on) + 0
  (telemetry-off) = **2,000**, matching the 2,100 total *runs* only if the
  100 telemetry-off runs — which write no `metrics.csv` — are counted as
  files that do not exist. That record's author confirmed this was an
  error in `docs/evidence/p4-ablation-campaign.md` itself (not in this
  manifest) and corrected the wording at that document's "Source CSVs and
  their hashes" section: it now reads "Blocks A-D ran 2 100 processes; of
  those, 2 000 wrote a per-run `metrics.csv` file", distinguishing the
  2,100 run count (still correct, unchanged everywhere else in that
  document) from the 2,000 file count (the number that was wrong). A
  reader comparing an older copy of `p4-ablation-campaign.md` against this
  manifest can use this note to know the "2,100 files" wording was a
  known, since-fixed error, not a live disagreement between the two
  documents.
- Block 0 and Block 0b (calibration) and Block E (parity, committed
  directly, see Section 3.2) are outside the 2,100-run Blocks A–D count
  and are listed separately above and in Section 3.

## 5. Numbers with no committed CSV behind them

This list should be empty. It is not. Per the Task 6 brief: **the number
comes out of the manuscript, not the rule.**

### 5.1 Claim C3's zero-copy rendering result — confirmed, no committed CSV

`docs/paper-claims.md` claim C3 ("Live CUDA–OpenGL rendering at 10,000
agents without device-to-host state readback") cites, as its evidence:

> `docs/cpp-port-notes.md` Phase R3 checkpoint (2026-08-08, MSVC/CUDA
> Release): 2,100 frames at 2560×1440, VSync off, 300 warm-up frames
> discarded, final 1,800 measured; CUDA–GL pack CPU p99 `0.342` ms against
> a `0.500` ms limit, total frame CPU + present p99 `2.397` ms against
> `16.667` ms, zero dropped frames; a 120-frame Nsight Systems trace
> reported no device-to-host memcpy

`docs/cpp-port-notes.md`'s own Phase R3 checkpoint (lines 516–531) records
this same table of numbers in prose and states: *"Evidence is
`out/r3-profile.csv`, `out/r3.png`, and `out/r3-nsys.nsys-rep`."*

This was verified directly:

- `out/r3-profile.csv` **is not, and has never been, tracked by git** —
  `git log --all --oneline -- '*r3-profile.csv*'` returns nothing, and
  `git ls-files` finds no `r3*` path anywhere under `docs/evidence/`.
- `/out/` is listed in `.gitignore` (line 2) in its entirety;
  `git check-ignore -v out/r3-profile.csv` confirms the file is ignored.
  The file exists on the local disk today (`out/r3-profile.csv`,
  `out/r3.png`, `out/r3-nsys.nsys-rep` are all present), but that is local
  build output, not repository evidence, and it is not reproducible from
  the committed tree.

**Consequence, per the brief's rule: the number comes out of the
manuscript.** No figure or table in `paper/tools/p5_figures.py` may cite
`0.342` ms, `2.397` ms, or the other R3-checkpoint figures until one of
two things happens:

1. `out/r3-profile.csv` (or an equivalent re-run) is committed under
   `docs/evidence/`, hashed, and added to this manifest; or
2. Claim C3 is reported in the manuscript from its **test** evidence only
   — the `[r3]` GL-free and CUDA acceptance suites (110/115 tests passing)
   and the Nsight Systems no-device-to-host-memcpy finding as a pass/fail
   result — without quoting the specific millisecond figures above, since
   those figures have no committed CSV behind them.

### 5.2 R6 acceptance's post-change measurement — a second, same-shaped gap

`docs/evidence/r6-acceptance.md` reports:

| Measurement | Frame CPU p99 |
|---|---:|
| Pre-R6 baseline (`r6-baseline-cuda-2000.csv`) | 0.9511 ms |
| R6 acceptance (`out/r6-profile.csv`) | 0.9869 ms |
| Change | +3.76% |

The pre-R6 baseline row is backed by the committed
`docs/evidence/r6-baseline-cuda-2000.csv` (Section 3.6, hash above). The
**R6 acceptance row — 0.9869 ms, and the derived +3.76% change that is R6's
actual pass/fail number against its 5% limit — is sourced only from
`out/r6-profile.csv`**, which sits under the same gitignored `/out/` tree
confirmed in 5.1 and is not committed anywhere in this repository's
history.

**Consequence:** `0.9869` ms and the `+3.76%` regression figure have no
committed CSV behind them and must not appear in the manuscript as
written. R6 is not currently cited by any claim in `docs/paper-claims.md`
(C4/C7/C8 cite R10/R11 instead) or by any figure in
`paper/tools/p5_figures.py`, so this is not yet blocking a manuscript
number — but if Tasks 9–13 narrate the R6→R11 renderer-acceptance chain
(a natural place for it, since R7–R11 are all committed and cited), R6's
post-change number needs the same fix as C3: commit the raw profile, or
report R6 as a pass/fail gate result without the specific millisecond
figures.

### 5.3 Checked and cleared

For completeness, since the brief asks the search to be thorough: every
other `out/`-path evidence citation found across `docs/cpp-port-notes.md`
and `docs/evidence/*.md` was checked and is **not** a gap of this kind:

- `docs/evidence/p1-measurement-integrity.md` cites six `out/p1-*.csv`
  smoke files by name (§"Scratch examples..."). The document itself
  labels these *"ignored build output, not retained publication
  evidence"* and states outright that the smoke numbers derived from them
  (e.g. "RTF 146.68 at N=100") *"are small smoke runs, not manuscript
  performance evidence."* They are self-disclaimed, not silently missing.
- `docs/evidence/p3-cuda-parity.md` (line 32) references
  `out/p1-cpu-end-to-end-release.csv` only to note it remains reproducible
  from its recorded command; it backs no P3 number itself.
- `docs/cpp-port-notes.md` Phase R0 and Phase R2 checkpoints (`out/r0-*`,
  `out/r2-profile.csv`) are also gitignored and uncommitted, matching the
  R3/R6 pattern exactly, but neither is currently cited by any claim in
  `docs/paper-claims.md` or any figure — there is no manuscript number at
  risk from them today. They would need the same treatment as 5.1/5.2 the
  moment a claim or figure cites them.
- `docs/cpp-port-notes.md` line 283 (`out/phase7-benchmark.csv`) backs
  only the historical-compatibility plot check in P1, already covered by
  the P1 self-disclaimer above.
- Claim C1's per-scenario RMS values (`docs/cpp-port-notes.md` Phase 3
  checkpoint, e.g. arrow `2.60928e-06` m) come from
  `tests/test_phase3_trajectory.cpp`, a `ctest` assertion that prints
  results to its own log rather than writing a CSV. This is architecturally
  different from 5.1/5.2: the claim's Evidence column already names the
  test file, not a CSV, as authoritative, and the gate is `rms <= 0.05` m
  (reproducible by rerunning `ctest`), not a quoted CSV row. It is noted
  here as a boundary case rather than folded into 5.1/5.2: if the
  manuscript quotes the specific per-scenario RMS values (rather than just
  "passed the `<=0.05` m gate"), those specific numbers would need the
  same treatment.
- Claim C4's R10 figure is **not** a third gap of the 5.1/5.2 kind, but it
  does need naming. `docs/evidence/r10-acceptance.md` reports a
  best-of-ten-trials telemetry p99 of `0.4243` ms; the nine other trials'
  CSVs were not retained, so that specific figure is not recomputable from
  anything committed. The retained trial's CSV
  (`docs/evidence/r10-telemetry-cuda-2000.csv`) is committed and hashed in
  Section 3.6, and the manuscript reports C4's R10 point from it alone —
  the worst of that trial's three telemetry-aggregation samples,
  `0.4417` ms — rather than from the unretained best-of-ten. No manuscript
  number therefore depends on a missing file, which is why this is recorded
  here rather than as a gap in Section 5.1/5.2.
- Claim C8's SHA-256 frame-digest determinism claim
  (`21402237...FA202D2`) is a hash of a single deterministic capture
  command, verified by rerunning that command — there is no "CSV behind
  it" question for a checksum of this kind, and it is not counted as a
  gap here.

## 6. Verification

Every hash in Sections 3 and 4 was computed with the script below,
re-run once after this document was written to confirm every stated hash
still matches the working tree.

```python
import hashlib, subprocess
from pathlib import Path

root = Path(r"C:\Users\gundo\CLionProjects\droneproject")
paths = subprocess.run(['git', 'ls-files', 'docs/evidence'], cwd=root,
                        capture_output=True, text=True, check=True).stdout.split()
paths = sorted(p for p in paths if p.endswith('.csv'))
for p in paths:
    data = (root / p).read_bytes()
    print(p, hashlib.sha256(data).hexdigest().upper(), len(data))
```

Re-running this against the working tree after the document was drafted
reproduced all 73 CSV hashes and all 8 raw-manifest hashes in Sections 3
and 4 exactly, with no differences.

## 7. Summary

- **4,280** files tracked by git under `docs/evidence/`.
- **73** committed CSVs hashed individually (Section 3), totaling
  **4,198,073 bytes**.
- **8** `raw-manifest.csv` indirection files hashed (Section 4), together
  accounting for **2,024** uncommitted per-run files totaling
  **441,851,755 bytes (≈442 MB)** deposited with the release rather than
  committed.
- **8** manuscript figures mapped to their committed CSV sources
  (Section 2). Against the finished manuscript, **24** of the 73 CSVs are
  read by a manuscript table, figure or Limitations item, **4** back an
  Architecture-section statement without a number being quoted, and the
  remaining **45** are named as not consumed by the manuscript, with the
  `docs/evidence/*.md` record that does cite them (Section 3).
- **2** confirmed gaps where a number is quoted in evidence with no
  committed CSV behind it (Section 5.1, 5.2), plus 5 checked-and-cleared
  near-misses documented in Section 5.3 for completeness.
