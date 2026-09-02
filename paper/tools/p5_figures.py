#!/usr/bin/env python3
"""Single figure driver spanning every phase's committed evidence.

The Day 7 acceptance checklist requires "one command generates all figures
from raw CSVs". `p4_figures.py` only reads the p4-aggregate tree; this driver
generalizes the same pattern across `docs/evidence/`. Every source is a
repository-relative path to a committed CSV -- never a rendered asset (claim
C17) and never anything outside `docs/evidence/` (rule 3: every figure names
the CSVs it was drawn from, and only committed, git-tracked evidence may
back a figure).

Output is vector PDF: MDPI submission takes vector figures, not raster PNGs.

The five P4 figures (ablation and scalability) are re-declared here with
repository-relative sources and rendered by importing the P4 renderer
functions, which each take an optional `save` callback (default: p4_figures'
own PNG writer) so this driver can redirect their output to PDF without
touching any shared module state. p4_figures.py's own reductions and
renderers are reused rather than duplicated. Task 4 appends P1/P2/P3
throughput, RTF, and telemetry-cost figures to `FIGURES` below.

Reductions are pure and stdlib-only; matplotlib is imported only to render,
and only inside `build_all`, so a machine without a plotting stack can still
run the contract tests.
"""

from __future__ import annotations

import argparse
import subprocess
from dataclasses import dataclass
from pathlib import Path

import p4_figures

# Re-used, not re-implemented: p4_figures owns the dataclass, the reductions,
# and the renderers. Importing Figure (rather than redefining an identical
# dataclass under this module) keeps instances comparable: two structurally
# identical but separately-defined @dataclass types never compare equal to
# each other, since dataclass equality is gated on class identity.
from p4_figures import (  # noqa: F401
    Figure, read_rows, scalability, distributions, forest, dilution)

# aggregate_metrics is pure stdlib (Fraction/math only, no matplotlib), so
# these reductions stay importable -- and testable -- on a machine with no
# plotting stack, same as everything else in this module below build_all.
from aggregate_metrics import exact_mean, student_t_half_width


FORMAT = 'pdf'
REPO_ROOT = Path(__file__).resolve().parents[2]
P4_AGGREGATE = 'docs/evidence/p4-aggregate'
P5_THROUGHPUT = 'docs/evidence/p5-raw/throughput'
BLOCK_D_RAW = 'docs/evidence/p4-raw/block-d'
GRID_SOURCE = '{}/end-to-end-grid.csv'.format(P5_THROUGHPUT)
ALL_PAIRS_SOURCE = '{}/end-to-end-all-pairs.csv'.format(P5_THROUGHPUT)
TELEMETRY_ON_SOURCE = '{}/telemetry-on/index.csv'.format(BLOCK_D_RAW)
TELEMETRY_OFF_SOURCE = '{}/telemetry-off/index.csv'.format(BLOCK_D_RAW)


def require_committed_source(path):
    """Refuse any source outside docs/evidence/ or not tracked by git.

    Mirrors p4_figures.require_aggregate's role but generalized: this driver
    spans phases, so the guard is "under docs/evidence/ and git-tracked"
    rather than "under one aggregate tree". A file that merely exists on disk
    but was never committed (e.g. a stray local scratch file) is rejected --
    only recorded evidence may back a figure.
    """
    candidate = Path(path)
    absolute = (REPO_ROOT/candidate) if not candidate.is_absolute() else candidate
    text = str(candidate).replace('\\', '/')
    if not text.startswith('docs/evidence/'):
        raise ValueError('figure source must be under docs/evidence/: {}'.format(path))
    if not absolute.is_file():
        raise ValueError('figure source does not exist: {}'.format(path))
    result = subprocess.run(
        ['git', 'ls-files', '--error-unmatch', text],
        cwd=REPO_ROOT, capture_output=True, text=True)
    if result.returncode != 0:
        raise ValueError('figure source is not tracked by git: {}'.format(path))
    return path


def require_csv_sources(sources):
    """Claim C17: a figure plots committed CSV data, never rendered assets."""
    for source in sources:
        text = str(source).replace('\\', '/')
        if not text.endswith('.csv'):
            raise ValueError('figure source is not a CSV: {}'.format(source))
        if 'assets' in text.split('/'):
            raise ValueError('figure source contains assets/ content: {}'.format(source))
    return tuple(sources)


def _p4_sources(*names):
    return tuple('{}/{}'.format(P4_AGGREGATE, name) for name in names)


def _rebase(spec):
    """Re-declare a P4 Figure spec with repository-relative sources."""
    return Figure(
        name=spec.name, title=spec.title,
        sources=_p4_sources(*spec.sources),
        caption=spec.caption, panels=spec.panels)


# The renderers take the aggregate root as an argument, so they need no
# change; only the spec's declared `sources` move from aggregate-relative to
# repository-relative so the contract test can resolve them against the repo
# root without knowing which aggregate tree each figure lives under.
FIGURES = tuple(_rebase(spec) for spec in p4_figures.FIGURES)


def _save_as_pdf(figure, path):
    """The `save` callback passed into each reused P4 renderer, in place of
    p4_figures' own default `_save`. No shared module state is mutated: each
    renderer function takes `save` as an ordinary optional parameter
    (defaulting to p4_figures' own PNG writer), so passing this callback
    explicitly leaves p4_figures.py's default behaviour -- and any other
    caller of its renderers or RENDERERS dict in the same process -- completely
    unaffected. `path` arrives with the '.png' suffix the renderer bodies
    hardcode; assert that and swap it for '.pdf' so the file that lands on
    disk matches FORMAT, rather than silently mis-handling a future figure
    name that happens to contain a period. PDF-native metadata keys are used
    since matplotlib's PDF backend does not accept the PNG-only 'Software' key
    p4_figures.py uses.
    """
    path = Path(path)
    if path.suffix != '.png':
        raise ValueError('expected a p4_figures .png path to redirect to pdf: {}'
                         .format(path))
    figure.savefig(path.with_suffix('.pdf'), format='pdf',
                    metadata={'Creator': 'p5_figures'})


def _p4_renderer(name):
    renderer = p4_figures.RENDERERS[name]

    def render(pyplot, spec, root, output):
        # p4_figures renderers expect an aggregate-relative Figure (whose
        # .sources omit the docs/evidence/p4-aggregate/ prefix) and an
        # aggregate root to resolve against; adapt this driver's
        # repository-relative spec back to that shape.
        original = next(s for s in p4_figures.FIGURES if s.name == name)
        renderer(pyplot, original, root/P4_AGGREGATE, output, save=_save_as_pdf)

    return render


RENDERERS = {spec.name: _p4_renderer(spec.name) for spec in p4_figures.FIGURES}


# --- Task 4: throughput, RTF and telemetry-cost figures -------------------
#
# f6-throughput and f7-rtf read P5 Task 2's two end-to-end sweeps
# (docs/evidence/p5-throughput.md is the binding source). f8-telemetry reads
# the two raw Block D indexes rather than
# docs/evidence/p4-aggregate/block-d/run-outcomes.csv: that aggregate carries
# outcomes and coverage only (p4_statistics.RUN_FIELDS has no wall-time
# column), never per-run wall times, so the telemetry-cost figure is sourced
# from the raw indexes, which do (Ruling 1).

def _number(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def _count(value):
    try:
        return int(value)
    except (TypeError, ValueError):
        return None


def steady_state_basis(search, backend, drones):
    """Which repeats back one (search, backend, N) throughput/RTF cell.

    The basis is uniform: **every** cell is drawn from repeats 2-10, the
    steady-state convention of docs/evidence/p5-throughput.md ("Steady-state
    figures"), with a single documented exception -- CPU all-pairs N=1,000,
    which uses repeats 3-10.

    Why uniform rather than per-cell. The source record documents four GPU
    cells whose repeat 1 is a large, undiagnosed timing outlier (grid
    N=2,000/10,000 and all-pairs N=1,000/2,000; see "First-repeat effect on
    the GPU arm and one CPU cell") and directs that those be plotted from
    repeats 2-10. At the remaining cells its steady-state and aggregate
    columns agree to within 1.03%, so either column *may* be used there --
    but mixing the two bases across one table or one curve means adjacent
    points are not computed the same way, and it made the manuscript's
    tables disagree with these figures by up to 1.03% on the thirteen cells
    where the two documents had each picked a different permitted column.
    One basis everywhere removes that class of disagreement outright; every
    value it produces is still exactly a column of that record's
    "Steady-state figures" tables.

    The exception is the record's own. CPU all-pairs N=1,000 carries a
    separate, smaller anomaly ("A separate, smaller effect on the CPU arm at
    all-pairs N=1,000"): repeats 1-2 cluster low, repeats 3-10 cluster high.
    Its repeats-2-10 column still blends repeat 2's low value in with the
    eight high repeats (the document's footnote below the all-pairs table),
    so that one cell needs repeats 3-10.
    """
    if backend == 'cpu' and search == 'all-pairs' and drones == 1000:
        return 'repeats 3-10 (steady state)', range(3, 11)
    return 'repeats 2-10 (steady state)', range(2, 11)


@dataclass(frozen=True)
class ThroughputPoint:
    drone_count: int
    mean_ms: float
    low_ms: float
    high_ms: float
    rtf: float
    basis: str


def _repeat_means(rows, search, backend, drones):
    _, included = steady_state_basis(search, backend, drones)
    included_repeats = set(str(repeat) for repeat in included)
    values = []
    for row in rows:
        if row.get('search') != search or row.get('backend') != backend:
            continue
        if _count(row.get('drones')) != drones:
            continue
        if row.get('repeat') not in included_repeats:
            continue
        if row.get('status') != 'ok':
            continue
        value = _number(row.get('mean_ms'))
        if value is not None:
            values.append(value)
    return values


def throughput_series(grid_rows, all_pairs_rows):
    """Per (backend, search) list of ThroughputPoint, ordered by N.

    The mean and its Student-t 95% interval are computed across the
    included per-repeat mean_ms values -- an interval on the mean of repeat
    means, not the within-run stddev p4_figures.scalability's siblings warn
    against elsewhere. RTF follows the design record's definition
    (docs/p4-campaign-design.md Sec 6.4, quoted verbatim in
    docs/evidence/p5-throughput.md): 20 / mean_ms, since RTF =
    (n*0.02) / (sum_ms/1000) = 20/mean_ms for n samples averaging mean_ms.
    """
    series = {}
    for search, rows in (('grid', grid_rows), ('all-pairs', all_pairs_rows)):
        drone_counts = sorted(set(
            count for count in (_count(row.get('drones')) for row in rows)
            if count is not None))
        for backend in ('cpu', 'gpu'):
            points = []
            for drones in drone_counts:
                values = _repeat_means(rows, search, backend, drones)
                if not values:
                    continue
                basis, _ = steady_state_basis(search, backend, drones)
                mean = exact_mean(values)
                half = student_t_half_width(values)
                if isinstance(half, str):
                    low, high = mean, mean
                else:
                    low, high = mean-half, mean+half
                points.append(ThroughputPoint(drones, mean, low, high, 20.0/mean, basis))
            if points:
                series[(backend, search)] = points
    return series


def telemetry_pairs(on_rows, off_rows, backends=('cpu', 'gpu'),
                    drone_counts=(100, 500, 1000, 2000, 10000)):
    """Per (backend, N, 'on'|'off') list of the ten per-seed wall_seconds.

    Paired by `requested_backend`, not `backend` (Ruling 1): the
    telemetry-off arm writes no metrics CSV and no sidecar, so the resolved
    backend name is never filled in and its `backend` column still carries
    the requested label (e.g. 'gpu' rather than 'cuda'). Pairing on `backend`
    would silently drop every telemetry-off GPU row. Returns groups in
    backend/N/on-then-off order, each a (backend, drones, 'on'|'off',
    [wall_seconds...]) tuple, ready for one box per cell -- never a bar of
    the ten means.
    """
    groups = []
    for backend in backends:
        for drones in drone_counts:
            for label, rows in (('on', on_rows), ('off', off_rows)):
                values = []
                for row in rows:
                    if row.get('requested_backend') != backend:
                        continue
                    if _count(row.get('drone_count')) != drones:
                        continue
                    if row.get('status') != 'success':
                        continue
                    value = _number(row.get('wall_seconds'))
                    if value is not None:
                        values.append(value)
                if values:
                    groups.append((backend, drones, label, values))
    return groups


THROUGHPUT_CAPTION = (
    'P5 Task 2 end-to-end throughput sweeps (docs/evidence/p5-throughput.md), '
    'grid and all-pairs neighbor search, CPU and GPU backends, N in '
    '{100, 500, 1,000, 2,000, 10,000} for grid and {100, 500, 1,000, 2,000} '
    'for all-pairs -- all-pairs has no N=10,000 cell, a recorded absence, '
    'not missing data. Points are the mean of each cell\'s per-repeat '
    'mean ms/step values; bars are the across-repeat Student-t 95% interval '
    'on that mean, not the within-run stddev. Every cell is drawn from '
    'repeats 2-10 (the source record\'s steady-state basis), with one '
    'documented exception: the CPU all-pairs N=1,000 cell uses repeats 3-10, '
    'because its own separate anomaly puts repeats 1-2 low and repeats 3-10 '
    'high, so a repeats-2-10 mean would still blend repeat 2 in (see '
    '"Steady-state figures" and its footnote in the source record). Repeat 1 '
    'is excluded everywhere rather than only at the four GPU cells that '
    'need it (grid N=2,000/10,000; all-pairs N=1,000/2,000), so that no two '
    'points on one curve are computed on different bases. The single hollow '
    'marker is that repeats-3-10 exception; every filled marker is '
    'repeats 2-10. Single '
    'machine throughout (docs/evidence/p0-baseline.md); no number here '
    'generalizes to other hardware.')

RTF_CAPTION = (
    'Real-time factor (RTF = 20 / mean ms-per-step) against swarm size N, '
    'log-log, from the same P5 Task 2 sweeps and the same repeat basis and '
    'hollow/filled marker convention as f6-throughput.pdf -- repeats 2-10 '
    'everywhere except the single hollow-marked CPU all-pairs N=1,000 cell, '
    'which uses repeats 3-10; see that caption for why. '
    'RTF spans roughly 1.4-462 across the swept N, over two decades, '
    'so the y-axis is logarithmic like the x-axis; a linear y-axis collapses '
    'the RTF=1 line and every curve\'s approach to it into an unreadable '
    'band a few pixels tall. The dotted horizontal line marks RTF = 1 (real '
    'time). This measurement '
    'does not validate claim C11\'s N=1,250 legacy dispatch threshold and is '
    'not reported as an end-to-end crossover or a parity result for that '
    'claim: C11 was derived from a different, simplified ISwarmBackend '
    'microbenchmark, not this full Simulation::step() path (see '
    'docs/evidence/p5-throughput.md, "A crossover appears -- and it is '
    'explicitly not C11"). Single machine throughout '
    '(docs/evidence/p0-baseline.md); no number here generalizes to other '
    'hardware.')

TELEMETRY_CAPTION = (
    'Box plots of the ten per-seed wall_seconds values per (backend, N, '
    'telemetry on/off) cell, from the two raw Block D indexes -- '
    'docs/evidence/p4-aggregate/block-d/run-outcomes.csv carries outcomes '
    'and coverage only, never per-run wall time. The telemetry-on and '
    'telemetry-off arms are paired by requested_backend, not backend: with '
    'telemetry disabled no metrics CSV or sidecar is written, so the '
    'resolved backend name (e.g. "cuda") is never filled in and the '
    'telemetry-off row still carries the requested label ("gpu") in its own '
    'backend column. Boxes are quartiles with the median line and 1.5 IQR '
    'whiskers over the individual per-seed runs; outliers are drawn. No bar '
    'of the ten means appears in this figure. The CPU panel\'s y-axis is '
    'logarithmic (its wall time spans ~0.34-53 s across N, over two '
    'decades, and reads as a flat line near zero on a linear axis); the GPU '
    'panel stays linear (~1.5-7.6 s across N, under one decade, where '
    'linear already keeps each N\'s on/off pair legible). The two panels do '
    'not share a y-axis. Single machine throughout '
    '(docs/evidence/p0-baseline.md); no number here generalizes to other '
    'hardware.')

NEW_FIGURES = (
    Figure(
        name='f6-throughput',
        title='End-to-end throughput against swarm size, both backends and search modes',
        sources=(GRID_SOURCE, ALL_PAIRS_SOURCE),
        caption=THROUGHPUT_CAPTION),
    Figure(
        name='f7-rtf',
        title='Real-time factor against swarm size, both backends and search modes',
        sources=(GRID_SOURCE, ALL_PAIRS_SOURCE),
        caption=RTF_CAPTION),
    Figure(
        name='f8-telemetry',
        title='Telemetry on/off wall-time cost, per backend and swarm size',
        sources=(TELEMETRY_ON_SOURCE, TELEMETRY_OFF_SOURCE),
        caption=TELEMETRY_CAPTION),
)

FIGURES = FIGURES + NEW_FIGURES

_SEARCH_LINESTYLE = {'grid': '-', 'all-pairs': '--'}
_SEARCH_MARKER = {'grid': 'o', 'all-pairs': 's'}
_BACKEND_COLOR = {'cpu': 'C0', 'gpu': 'C1'}
# f8-telemetry's CPU panel spans ~0.34-53 s across N (~157x, over two
# decades) and reads as a flat line near zero on a linear axis; its GPU
# panel spans only ~1.5-7.6 s (~5x, under one decade), where linear already
# keeps each N's on/off pair legible and log would buy nothing. Chosen by
# inspecting both rendered panels (fix round 1), not by rule of thumb alone.
_TELEMETRY_LOG_Y_BACKENDS = {'cpu'}


def _draw_throughput_series(axis, series, value_of, low_of=None, high_of=None):
    """One line per (backend, search); each point's marker fill encodes its
    `ThroughputPoint.basis` -- filled for the repeats-2-10 steady-state
    basis every cell uses, hollow for the single cell that departs from it
    (CPU all-pairs N=1,000, repeats 3-10; see `steady_state_basis`). Since
    the basis is otherwise uniform, exactly one marker in each figure is
    hollow, and that is the point of the convention: it marks the one cell
    whose basis a reader cannot assume from the caption's general rule.
    Points are drawn one at a time, separately from the connecting line, so
    each can carry its own fill; the line/error-bar call itself carries no
    markers to avoid drawing every point twice.
    """
    for backend, search in sorted(series):
        points = series[(backend, search)]
        counts = [point.drone_count for point in points]
        values = [value_of(point) for point in points]
        color = _BACKEND_COLOR[backend]
        linestyle = _SEARCH_LINESTYLE[search]
        marker = _SEARCH_MARKER[search]
        label = '{} / {}'.format(backend, search)
        if low_of is not None:
            lower = [value_of(point)-low_of(point) for point in points]
            upper = [high_of(point)-value_of(point) for point in points]
            axis.errorbar(counts, values, yerr=[lower, upper], capsize=2,
                          color=color, linestyle=linestyle, marker='None',
                          elinewidth=0.9, label=label)
        else:
            axis.plot(counts, values, color=color, linestyle=linestyle,
                      marker='None', label=label)
        for point in points:
            filled = point.basis.startswith('repeats 2-10')
            axis.plot([point.drone_count], [value_of(point)], marker=marker,
                      markersize=5, linestyle='None',
                      markerfacecolor=color if filled else 'none',
                      markeredgecolor=color, markeredgewidth=1.1)


def _render_throughput(pyplot, spec, root, output):
    grid_rows = read_rows(root/spec.sources[0])
    all_pairs_rows = read_rows(root/spec.sources[1])
    series = throughput_series(grid_rows, all_pairs_rows)
    figure, axis = pyplot.subplots(figsize=(6.4, 4.6))
    _draw_throughput_series(axis, series, lambda point: point.mean_ms,
                            low_of=lambda point: point.low_ms,
                            high_of=lambda point: point.high_ms)
    axis.set_xscale('log')
    axis.set_yscale('log')
    axis.set_xlabel('swarm size N')
    axis.set_ylabel('mean ms/step')
    axis.legend(fontsize=7)
    figure.suptitle(spec.title)
    figure.savefig(output/(spec.name+'.pdf'), format='pdf',
                    metadata={'Creator': 'p5_figures'})
    pyplot.close(figure)


def _render_rtf(pyplot, spec, root, output):
    grid_rows = read_rows(root/spec.sources[0])
    all_pairs_rows = read_rows(root/spec.sources[1])
    series = throughput_series(grid_rows, all_pairs_rows)
    figure, axis = pyplot.subplots(figsize=(6.4, 4.6))
    _draw_throughput_series(axis, series, lambda point: point.rtf)
    axis.axhline(1.0, color='black', linewidth=0.8, linestyle=':', zorder=0)
    axis.set_xscale('log')
    # RTF spans ~1.4-462 (more than two decades); a linear axis collapses
    # the RTF=1 reference line and every curve's approach to it -- the
    # figure's entire purpose -- into an unreadable band a few pixels tall.
    # Log-y matches how f6-throughput already handles the same dynamic
    # range. The explicit bottom keeps RTF=1 comfortably inside the frame
    # rather than flush against it, regardless of exactly where the data's
    # own minimum falls.
    axis.set_yscale('log')
    bottom, top = axis.get_ylim()
    axis.set_ylim(bottom=min(bottom, 0.85), top=top)
    axis.set_xlabel('swarm size N')
    axis.set_ylabel('RTF (simulated / wall time)')
    axis.legend(fontsize=7)
    figure.suptitle(spec.title)
    figure.savefig(output/(spec.name+'.pdf'), format='pdf',
                    metadata={'Creator': 'p5_figures'})
    pyplot.close(figure)


def _render_telemetry(pyplot, spec, root, output):
    on_rows = read_rows(root/spec.sources[0])
    off_rows = read_rows(root/spec.sources[1])
    backends = ('cpu', 'gpu')
    figure, axes = pyplot.subplots(1, len(backends), figsize=(11, 4.4))
    for axis, backend in zip(axes, backends):
        groups = telemetry_pairs(on_rows, off_rows, backends=(backend,))
        labels = ['N={} {}'.format(drones, label) for _, drones, label, _ in groups]
        values = [values for _, _, _, values in groups]
        if values:
            axis.boxplot(values, whis=1.5, showfliers=True,
                        flierprops=dict(marker='.', markersize=3, alpha=0.4),
                        medianprops=dict(linewidth=1.4))
            axis.set_xticks(range(1, len(labels)+1))
            axis.set_xticklabels(labels, rotation=60, ha='right', fontsize=7)
        if backend in _TELEMETRY_LOG_Y_BACKENDS:
            axis.set_yscale('log')
        axis.set_title(backend, loc='left')
        axis.set_ylabel('wall time per run (s)')
    figure.suptitle(spec.title)
    figure.savefig(output/(spec.name+'.pdf'), format='pdf',
                    metadata={'Creator': 'p5_figures'})
    pyplot.close(figure)


RENDERERS.update({
    'f6-throughput': _render_throughput,
    'f7-rtf': _render_rtf,
    'f8-telemetry': _render_telemetry,
})


def _style(pyplot):
    pyplot.rcParams.update({
        'figure.dpi': 140, 'font.size': 9,
        'axes.grid': True, 'grid.alpha': 0.3, 'axes.axisbelow': True,
        'legend.frameon': False, 'figure.constrained_layout.use': True,
    })


def write_captions(output, sources=FIGURES):
    lines = ['# P5 figures -- captions and sources', '',
             'Generated by `paper/tools/p5_figures.py`. Every figure below is',
             'drawn only from CSVs committed under `docs/evidence/`. No figure',
             'contains rendered-asset content (claim C17), and every figure',
             'names the CSVs it was drawn from (rule 3).', '']
    for spec in sources:
        lines.append('## `{}.pdf` -- {}'.format(spec.name, spec.title))
        lines.append('')
        lines.append(spec.caption)
        lines.append('')
        lines.append('Sources:')
        lines.append('')
        for source in spec.sources:
            lines.append('- `{}`'.format(source))
        lines.append('')
    with open(output/'captions.md', 'w', encoding='utf-8', newline='\n') as stream:
        stream.write('\n'.join(lines))


def build_all(sources=FIGURES, output=Path('paper/figures')):
    """Validate every declared source, render every figure, write captions.

    `sources` is the tuple of `Figure` specs to build, defaulting to the
    module's `FIGURES`; Task 4 appends P1/P2/P3 figures there, so the CLI
    picks those up automatically without passing anything new here. Returns
    the list of PDF paths written.
    """
    output = Path(output)
    for spec in sources:
        require_csv_sources(spec.sources)
        for source in spec.sources:
            require_committed_source(source)

    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot

    _style(pyplot)
    output.mkdir(parents=True, exist_ok=True)
    written = []
    for spec in sources:
        RENDERERS[spec.name](pyplot, spec, REPO_ROOT, output)
        written.append(output/(spec.name+'.pdf'))
    write_captions(output, sources)
    return written


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('paper/figures'))
    arguments = parser.parse_args()
    try:
        build_all(FIGURES, arguments.output)
    except (ValueError, OSError) as error:
        parser.exit(2, 'p5 figures: {}\n'.format(error))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
