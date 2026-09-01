#!/usr/bin/env python3
"""P4 campaign figures.

Reads only the derived CSVs under docs/evidence/p4-aggregate/ and writes PNGs
plus a caption file into a child directory of that same tree. No simulation,
no measurement, and no rendered asset ever enters a figure: claim C17 blocks
any figure containing assets/ content, so every source is checked to be an
aggregate CSV before a canvas is opened. Rule 3 requires each figure to name
the CSVs it was drawn from; captions.md carries those paths.

Distributions are drawn as box plots over the per-run values, never as bars of
means alone. Scalability curves carry the Student-t intervals computed by
p4_statistics.py (group_ci95_t), not a normal approximation.

Reductions are pure and stdlib-only; matplotlib is imported only to render.
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass, field
from pathlib import Path


ABLATIONS = ('apf-no-tangent', 'apf-no-lookahead', 'apf-no-closing-rate', 'apf-naive')
CONTROLLERS = ('apf-full',) + ABLATIONS
# Amendment A5: the confirmatory primaries are the three continuous outcomes
# measured to vary. S1 and S4 are constant by construction and are diagnostics.
PRIMARY = ('s5_mean_path_length', 's2b_contacts', 's6_separation_floor')
LABELS = {'s5_mean_path_length': 'S5 mean path length (m)',
          's2b_contacts': 'S2b conservative contacts',
          's6_separation_floor': 'S6 separation floor (m)'}
# Amendment A6 stopped the ablation and density blocks at N = 2,000.
CAMPAIGN_N = (100, 500, 1000, 2000)
DENSE_SPACING = '10.8'
SPARSE_SPACING = 'automatic'
CONFIGURATIONS = ('patrol-dense', 'survey-dense', 'patrol-dense-stress')


@dataclass(frozen=True)
class Point:
    drone_count: int
    mean: float
    low: float
    high: float
    n_included: int


@dataclass(frozen=True)
class Entry:
    controller: str
    outcome: str
    difference: float
    low: float
    high: float
    significant: bool
    holm_rank: str


@dataclass(frozen=True)
class Effect:
    drone_count: int
    difference: float
    low: float
    high: float


@dataclass(frozen=True)
class Figure:
    name: str
    title: str
    sources: tuple
    caption: str
    panels: tuple = field(default=())


def require_aggregate(path):
    """Refuse any destination outside docs/evidence/p4-aggregate/.

    Mirrors p4_statistics._protect_outputs: derived output never lands in the
    immutable raw tree, and a directory link cannot redirect it there either.
    """
    candidates = (Path(path).absolute(), Path(path).resolve())
    for candidate in candidates:
        if not any(part.name == 'p4-aggregate' and part.parent.name == 'evidence'
                   and part.parent.parent.name == 'docs'
                   for part in (candidate,)+tuple(candidate.parents)):
            raise ValueError('figures must be written under docs/evidence/p4-aggregate/')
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


def read_rows(path):
    with open(path, encoding='utf-8', newline='') as stream:
        return list(csv.DictReader(stream))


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


def _matches(row, filters):
    return all(row.get(key) == value for key, value in filters.items())


def scalability(rows, outcome, block='A'):
    """Per-backend mean and Student-t interval against N, ordered by N."""
    series = {}
    for row in rows:
        if row.get('block') != block or row.get('outcome') != outcome:
            continue
        if row.get('status') != 'success':
            continue
        count = _count(row.get('drone_count'))
        mean = _number(row.get('mean'))
        low = _number(row.get('ci95_t_low'))
        high = _number(row.get('ci95_t_high'))
        if count is None or mean is None or low is None or high is None:
            continue
        series.setdefault(row['backend'], []).append(
            Point(count, mean, low, high, _count(row.get('n_included')) or 0))
    for backend in series:
        series[backend].sort(key=lambda point: point.drone_count)
    return series


def distributions(rows, outcome, order, key='controller', **filters):
    """Per-run values grouped for a box plot, in the requested group order."""
    grouped = {}
    for row in rows:
        if not _matches(row, filters):
            continue
        value = _number(row.get(outcome))
        if value is None:
            continue
        grouped.setdefault(row.get(key), []).append(value)
    return [(label, grouped[label]) for label in order if grouped.get(label)]


def forest(rows, outcome, configuration):
    """Confirmatory comparisons for one outcome and configuration."""
    entries = {}
    for row in rows:
        if row.get('family') != 'confirmatory':
            continue
        if row.get('configuration') != configuration or row.get('outcome') != outcome:
            continue
        difference = _number(row.get('welch_difference'))
        low = _number(row.get('welch_ci_low'))
        high = _number(row.get('welch_ci_high'))
        if difference is None or low is None or high is None:
            continue
        entries[row['controller']] = Entry(
            row['controller'], outcome, difference, low, high,
            row.get('holm_significant') == '1', row.get('holm_rank', ''))
    return [entries[name] for name in ABLATIONS if name in entries]


def dilution(rows, outcome, controllers, block='B', scenario='patrol'):
    """N-wise exploratory effects, for reading dilution against N."""
    series = {}
    for row in rows:
        if row.get('configuration') != 'N-wise' or row.get('outcome') != outcome:
            continue
        if row.get('block') != block or row.get('scenario') != scenario:
            continue
        if row.get('controller') not in controllers:
            continue
        count = _count(row.get('drone_count'))
        difference = _number(row.get('welch_difference'))
        low = _number(row.get('welch_ci_low'))
        high = _number(row.get('welch_ci_high'))
        if count is None or difference is None or low is None or high is None:
            continue
        series.setdefault(row['controller'], []).append(
            Effect(count, difference, low, high))
    for controller in series:
        series[controller].sort(key=lambda effect: effect.drone_count)
    return series


FIGURES = (
    Figure(
        name='f1-scalability',
        title='Outcome scalability against swarm size, both backends',
        sources=('block-a/cell-summary.csv',),
        caption=(
            'Block A, apf-full on patrol at 10.8 m pinned spacing, 10 seeds per '
            'cell, CPU and CUDA arms. Markers are cell means; bands are the '
            'group_ci95_t Student-t 95% intervals from p4_statistics.py. The '
            'horizontal axis is logarithmic in N.'),
        panels=PRIMARY),
    Figure(
        name='f2-ablation-distributions',
        title='Per-run outcome distributions by controller, both primary scenarios',
        sources=('block-b/run-outcomes.csv',),
        caption=(
            'Block B, CUDA, 10.8 m dense spacing, seeds 1001-1030, N pooled over '
            '{100, 500, 1000, 2000}. Boxes are quartiles with the median line and '
            '1.5 IQR whiskers over the individual runs; outliers are drawn. No '
            'bar of means appears in this figure. Pooling over N matches the '
            'pooling the confirmatory family uses.'),
        panels=PRIMARY),
    Figure(
        name='f3-density-contrast',
        title='Dense against sparse spacing, per controller (prediction P-3)',
        sources=('block-b/run-outcomes.csv', 'block-c/run-outcomes.csv'),
        caption=(
            'Block B at 10.8 m pinned spacing against Block C at the shipped '
            'automatic spacing, both CUDA patrol, seeds 1001-1030, N pooled over '
            '{100, 500, 1000, 2000}. P-3 predicted that ablation effects vanish '
            'under sparse spacing at N >= 1,000; the paired boxes are what that '
            'prediction is read against.'),
        panels=PRIMARY),
    Figure(
        name='f4-confirmatory-forest',
        title='The 36 confirmatory comparisons under Holm-Bonferroni',
        sources=('campaign/contrasts.csv',),
        caption=(
            'Every comparison in the pre-registered family of 36, computed once '
            'over all blocks so Holm-Bonferroni is applied a single time. Points '
            'are Welch mean differences against apf-full, bars are 95% Welch '
            'intervals. Filled markers cleared their Holm threshold; hollow '
            'markers did not. A positive difference means the ablated controller '
            'scored higher on that outcome.'),
        panels=PRIMARY),
    Figure(
        name='f5-dilution-with-n',
        title='Ablation effect against swarm size (predictions P-1 and P-2)',
        sources=('block-b/contrasts.csv',),
        caption=(
            'Exploratory N-wise contrasts against apf-full, Block B CUDA patrol '
            'at 10.8 m dense spacing, 30 seeds per cell. Points are Welch mean '
            'differences with 95% intervals. P-1 predicted the obstacle-term '
            'ablations peak at N = 100 and N = 500 and dilute monotonically; P-2 '
            'predicted the inter-drone half of apf-no-closing-rate does not '
            'dilute. These are exploratory and carry no significance claim.'),
        panels=PRIMARY),
)


def _style(pyplot):
    pyplot.rcParams.update({
        'figure.dpi': 140, 'savefig.dpi': 140, 'font.size': 9,
        'axes.grid': True, 'grid.alpha': 0.3, 'axes.axisbelow': True,
        'legend.frameon': False, 'figure.constrained_layout.use': True,
    })


def _save(figure, path):
    # A fixed Software tag keeps the committed PNGs byte-stable across runs.
    figure.savefig(path, format='png', metadata={'Software': 'p4_figures'})


def _render_scalability(pyplot, spec, aggregate, output, save=_save):
    rows = read_rows(aggregate/spec.sources[0])
    figure, axes = pyplot.subplots(1, len(spec.panels), figsize=(11, 3.4))
    for axis, outcome in zip(axes, spec.panels):
        series = scalability(rows, outcome)
        for backend in sorted(series):
            points = series[backend]
            counts = [point.drone_count for point in points]
            axis.plot(counts, [point.mean for point in points], marker='o',
                      label=backend)
            axis.fill_between(counts, [point.low for point in points],
                              [point.high for point in points], alpha=0.2)
        axis.set_xscale('log')
        axis.set_xlabel('swarm size N')
        axis.set_ylabel(LABELS[outcome])
    axes[0].legend(title='backend')
    figure.suptitle(spec.title)
    save(figure, output/(spec.name+'.png'))
    pyplot.close(figure)


def _box(axis, groups, labels=None):
    axis.boxplot([values for _, values in groups], whis=1.5, showfliers=True,
                 flierprops=dict(marker='.', markersize=3, alpha=0.4),
                 medianprops=dict(linewidth=1.4))
    axis.set_xticks(range(1, len(groups)+1))
    axis.set_xticklabels(labels or [label for label, _ in groups],
                         rotation=30, ha='right')


def _render_ablation_distributions(pyplot, spec, aggregate, output, save=_save):
    rows = read_rows(aggregate/spec.sources[0])
    scenarios = ('patrol', 'survey')
    figure, axes = pyplot.subplots(len(scenarios), len(spec.panels), figsize=(11, 7))
    for row_index, scenario in enumerate(scenarios):
        for column, outcome in enumerate(spec.panels):
            axis = axes[row_index][column]
            groups = distributions(rows, outcome, order=CONTROLLERS, block='B',
                                   scenario=scenario, backend='cuda',
                                   formation_spacing=DENSE_SPACING)
            if groups:
                _box(axis, groups, [label.replace('apf-', '') for label, _ in groups])
            axis.set_ylabel(LABELS[outcome])
            if column == 0:
                axis.set_title(scenario, loc='left')
    figure.suptitle(spec.title)
    save(figure, output/(spec.name+'.png'))
    pyplot.close(figure)


def _render_density_contrast(pyplot, spec, aggregate, output, save=_save):
    dense = read_rows(aggregate/spec.sources[0])
    sparse = read_rows(aggregate/spec.sources[1])
    figure, axes = pyplot.subplots(1, len(spec.panels), figsize=(12, 3.8))
    for axis, outcome in zip(axes, spec.panels):
        paired, labels = [], []
        for controller in CONTROLLERS:
            for rows, tag, spacing in ((dense, 'dense', DENSE_SPACING),
                                       (sparse, 'sparse', SPARSE_SPACING)):
                block = 'B' if tag == 'dense' else 'C'
                groups = distributions(rows, outcome, order=(controller,),
                                       block=block, scenario='patrol',
                                       backend='cuda', formation_spacing=spacing)
                if groups:
                    paired.append(groups[0])
                    labels.append('{} {}'.format(controller.replace('apf-', ''), tag))
        if paired:
            _box(axis, paired, labels)
        axis.set_ylabel(LABELS[outcome])
    figure.suptitle(spec.title)
    save(figure, output/(spec.name+'.png'))
    pyplot.close(figure)


def _render_forest(pyplot, spec, aggregate, output, save=_save):
    rows = read_rows(aggregate/spec.sources[0])
    figure, axes = pyplot.subplots(1, len(spec.panels), figsize=(13.5, 4.6))
    for axis, outcome in zip(axes, spec.panels):
        # S6 differences are ~1e-3, so the default locator crowds the labels.
        axis.xaxis.set_major_locator(pyplot.MaxNLocator(nbins=4))
        labels, position = [], 0
        for configuration in CONFIGURATIONS:
            for entry in forest(rows, outcome, configuration):
                axis.errorbar(
                    entry.difference, position,
                    xerr=[[entry.difference-entry.low], [entry.high-entry.difference]],
                    fmt='o', markersize=4, capsize=2,
                    markerfacecolor='black' if entry.significant else 'none',
                    color='black')
                labels.append('{} / {}'.format(
                    configuration.replace('patrol-dense-stress', 'stress')
                    .replace('-dense', ''), entry.controller.replace('apf-', '')))
                position += 1
        axis.axvline(0.0, linewidth=0.8)
        axis.set_yticks(range(len(labels)))
        axis.set_yticklabels(labels, fontsize=7)
        axis.invert_yaxis()
        axis.set_xlabel('difference against apf-full, '+LABELS[outcome])
    figure.suptitle(spec.title)
    save(figure, output/(spec.name+'.png'))
    pyplot.close(figure)


def _render_dilution(pyplot, spec, aggregate, output, save=_save):
    rows = read_rows(aggregate/spec.sources[0])
    figure, axes = pyplot.subplots(1, len(spec.panels), figsize=(11, 3.6))
    for axis, outcome in zip(axes, spec.panels):
        series = dilution(rows, outcome, ABLATIONS)
        for controller in ABLATIONS:
            effects = series.get(controller)
            if not effects:
                continue
            counts = [effect.drone_count for effect in effects]
            axis.errorbar(
                counts, [effect.difference for effect in effects],
                yerr=[[e.difference-e.low for e in effects],
                      [e.high-e.difference for e in effects]],
                marker='o', markersize=4, capsize=2,
                label=controller.replace('apf-', ''))
        axis.axhline(0.0, linewidth=0.8)
        axis.set_xscale('log')
        axis.set_xlabel('swarm size N')
        axis.set_ylabel('difference, '+LABELS[outcome])
    axes[0].legend(fontsize=7)
    figure.suptitle(spec.title)
    save(figure, output/(spec.name+'.png'))
    pyplot.close(figure)


RENDERERS = {
    'f1-scalability': _render_scalability,
    'f2-ablation-distributions': _render_ablation_distributions,
    'f3-density-contrast': _render_density_contrast,
    'f4-confirmatory-forest': _render_forest,
    'f5-dilution-with-n': _render_dilution,
}


def write_captions(output, aggregate):
    lines = ['# P4 campaign figures — captions and sources', '',
             'Generated by `paper/tools/p4_figures.py`. Every figure below is',
             'drawn only from derived CSVs under `docs/evidence/p4-aggregate/`.',
             'No figure contains rendered-asset content (claim C17), and every',
             'figure names the CSVs it was drawn from (rule 3).', '']
    for spec in FIGURES:
        lines.append('## `{}.png` — {}'.format(spec.name, spec.title))
        lines.append('')
        lines.append(spec.caption)
        lines.append('')
        lines.append('Sources:')
        lines.append('')
        for source in spec.sources:
            lines.append('- `docs/evidence/p4-aggregate/{}`'.format(source))
        lines.append('')
    with open(output/'captions.md', 'w', encoding='utf-8', newline='\n') as stream:
        stream.write('\n'.join(lines))


def write_figures(aggregate, output):
    """Validate every source and the destination before opening any canvas."""
    aggregate = Path(aggregate)
    output = Path(require_aggregate(Path(output)))
    for spec in FIGURES:
        require_csv_sources(spec.sources)
        for source in spec.sources:
            if not (aggregate/source).is_file():
                raise ValueError('missing figure source: {}'.format(source))

    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot

    _style(pyplot)
    output.mkdir(parents=True, exist_ok=True)
    for spec in FIGURES:
        RENDERERS[spec.name](pyplot, spec, aggregate, output)
    write_captions(output, aggregate)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--aggregate', type=Path,
                        default=Path('docs/evidence/p4-aggregate'))
    parser.add_argument('--output', type=Path,
                        default=Path('docs/evidence/p4-aggregate/figures'))
    arguments = parser.parse_args()
    try:
        write_figures(arguments.aggregate, arguments.output)
    except (ValueError, OSError) as error:
        parser.exit(2, 'p4 figures: {}\n'.format(error))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
