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
from pathlib import Path

import p4_figures

# Re-used, not re-implemented: p4_figures owns the dataclass, the reductions,
# and the renderers. Importing Figure (rather than redefining an identical
# dataclass under this module) keeps instances comparable: two structurally
# identical but separately-defined @dataclass types never compare equal to
# each other, since dataclass equality is gated on class identity.
from p4_figures import (  # noqa: F401
    Figure, read_rows, scalability, distributions, forest, dilution)


FORMAT = 'pdf'
REPO_ROOT = Path(__file__).resolve().parents[2]
P4_AGGREGATE = 'docs/evidence/p4-aggregate'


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
