"""Hand-derived fixtures; all synthetic artifacts live in a temporary tree."""

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import p5_figures as figures


def matplotlib_available():
    # The reductions/guards are stdlib-only and always testable; only
    # rendering needs a plotting stack, so a machine without one skips
    # rather than fails.
    try:
        import matplotlib  # noqa: F401
    except ImportError:
        return False
    return True


def _git(args, cwd):
    return subprocess.run(['git']+list(args), cwd=cwd, capture_output=True, text=True)


class Contract(unittest.TestCase):
    def test_every_figure_declares_a_committed_csv_source(self):
        for spec in figures.FIGURES:
            self.assertTrue(spec.sources, spec.name)
            for source in spec.sources:
                self.assertTrue(source.endswith('.csv'), source)
                self.assertNotIn('assets', source)
                self.assertNotIn('..', source)

    def test_figure_names_are_unique(self):
        names = [spec.name for spec in figures.FIGURES]
        self.assertEqual(len(names), len(set(names)))

    def test_output_format_is_vector(self):
        # MDPI submission takes vector figures; PNG is not acceptable here.
        self.assertEqual(figures.FORMAT, 'pdf')

    def test_every_declared_source_exists_in_the_repository(self):
        root = Path(__file__).resolve().parents[2]
        for spec in figures.FIGURES:
            for source in spec.sources:
                self.assertTrue((root/source).is_file(), source)

    def test_figures_are_the_shared_p4_figures_dataclass(self):
        # Reused, not redefined: a separately-declared but structurally
        # identical dataclass would never compare equal to p4_figures'
        # Figure, since dataclass equality is gated on class identity.
        import p4_figures
        for spec in figures.FIGURES:
            self.assertIsInstance(spec, p4_figures.Figure)


class NewFigures(unittest.TestCase):
    def test_the_three_new_figures_are_declared(self):
        names = {spec.name for spec in figures.FIGURES}
        self.assertIn('f6-throughput', names)
        self.assertIn('f7-rtf', names)
        self.assertIn('f8-telemetry', names)

    def test_throughput_figures_read_the_p5_sweeps_not_block_d(self):
        # P4 Block D's GPU arm is empty; superseded by docs/evidence/p5-raw.
        for name in ('f6-throughput', 'f7-rtf'):
            spec = next(s for s in figures.FIGURES if s.name == name)
            self.assertTrue(any('p5-raw/throughput' in s for s in spec.sources))
            self.assertFalse(any('block-d/benchmark' in s for s in spec.sources))

    def test_telemetry_figure_reads_the_raw_block_d_indexes_not_run_outcomes(self):
        # docs/evidence/p4-aggregate/block-d/run-outcomes.csv has no wall-time
        # column (p4_statistics.RUN_FIELDS carries outcomes and coverage
        # only) -- Ruling 1 redirects this figure to the two raw indexes,
        # which carry wall_seconds per seed.
        spec = next(s for s in figures.FIGURES if s.name == 'f8-telemetry')
        self.assertTrue(any('telemetry-on/index.csv' in s for s in spec.sources))
        self.assertTrue(any('telemetry-off/index.csv' in s for s in spec.sources))
        self.assertFalse(any('run-outcomes.csv' in s for s in spec.sources))

    def test_rtf_caption_disclaims_c11_validation(self):
        spec = next(s for s in figures.FIGURES if s.name == 'f7-rtf')
        self.assertIn('C11', spec.caption)
        self.assertIn('1,250', spec.caption)

    def test_telemetry_caption_states_the_requested_backend_pairing_rule(self):
        spec = next(s for s in figures.FIGURES if s.name == 'f8-telemetry')
        self.assertIn('requested_backend', spec.caption)


def _throughput_row(**overrides):
    row = dict(schema_version='p1-v1', mode='end-to-end', backend='cpu',
               search='grid', drones='1000', seed='1001', repeat='1',
               samples='200', warmup='20',
               simulated_seconds_per_sample='0.020000000', mean_ms='1.0',
               median_ms='1.0', p95_ms='1.0', p99_ms='1.0', stddev_ms='0.1',
               min_ms='0.9', max_ms='1.1', rtf='20.0', status='ok')
    row.update(overrides)
    return row


def _telemetry_row(**overrides):
    row = dict(run_id='r', requested_backend='cpu', backend='cpu',
               drone_count='100', scenario='none', seed='1001',
               neighbor_search='grid', process_exit_code='0', status='success',
               metrics_path='', manifest_path='', stdout_path='', stderr_path='',
               controller='apf-full', formation_spacing='10.8', block='D',
               telemetry='on', wall_seconds='0.5', attempted_utc='')
    row.update(overrides)
    return row


class Reductions(unittest.TestCase):
    def test_steady_state_basis_is_uniform_except_one_cell(self):
        # Uniform basis: repeats 2-10 for every cell -- the four GPU cells
        # that require it and every cell where the source record would also
        # have permitted the ten-repeat aggregate. Mixing the two permitted
        # columns is what made the manuscript's tables and these figures
        # disagree on thirteen cells.
        uniform = [
            ('grid', 'gpu', 2000), ('grid', 'gpu', 10000),
            ('all-pairs', 'gpu', 1000), ('all-pairs', 'gpu', 2000),
            ('grid', 'cpu', 1000), ('grid', 'gpu', 100),
            ('all-pairs', 'gpu', 100), ('grid', 'cpu', 10000),
            ('all-pairs', 'cpu', 2000),
        ]
        for search, backend, drones in uniform:
            label, repeats = figures.steady_state_basis(search, backend, drones)
            self.assertEqual(list(repeats), list(range(2, 11)), (search, backend, drones))
            self.assertEqual(label, 'repeats 2-10 (steady state)')

        # The one documented exception, per the source record's own footnote.
        label, repeats = figures.steady_state_basis('all-pairs', 'cpu', 1000)
        self.assertEqual(list(repeats), list(range(3, 11)))
        self.assertEqual(label, 'repeats 3-10 (steady state)')

        # No cell anywhere is drawn from the ten-repeat aggregate.
        for search, counts in (('grid', (100, 500, 1000, 2000, 10000)),
                               ('all-pairs', (100, 500, 1000, 2000))):
            for backend in ('cpu', 'gpu'):
                for drones in counts:
                    _, repeats = figures.steady_state_basis(search, backend, drones)
                    self.assertNotIn(1, list(repeats), (search, backend, drones))

    def test_throughput_series_excludes_repeat_one_on_a_flagged_gpu_cell(self):
        rows = [_throughput_row(backend='gpu', search='grid', drones='2000',
                                repeat=str(r), mean_ms=str(1000.0 if r == 1 else 1.0))
                for r in range(1, 11)]
        series = figures.throughput_series(rows, [])
        points = series[('gpu', 'grid')]
        self.assertEqual(len(points), 1)
        # Repeat 1's outlier mean_ms=1000.0 must be excluded by the basis rule.
        self.assertAlmostEqual(points[0].mean_ms, 1.0)
        self.assertAlmostEqual(points[0].rtf, 20.0)

    def test_throughput_series_excludes_repeat_one_on_an_unflagged_cell_too(self):
        # An "unflagged" cell is no longer an exception: the uniform basis
        # drops repeat 1 here as well, so repeat 1's value cannot reach the
        # plotted mean on any cell.
        rows = [_throughput_row(backend='cpu', search='grid', drones='100',
                                repeat=str(r), mean_ms=str(1000.0 if r == 1 else 2.0))
                for r in range(1, 11)]
        series = figures.throughput_series(rows, [])
        points = series[('cpu', 'grid')]
        self.assertEqual(points[0].mean_ms, 2.0)
        self.assertEqual(points[0].low_ms, 2.0)
        self.assertEqual(points[0].high_ms, 2.0)

    def test_throughput_series_orders_by_drone_count_and_ignores_the_aggregate_row(self):
        rows = []
        for drones in (1000, 100):
            for r in range(1, 11):
                rows.append(_throughput_row(backend='cpu', search='grid',
                                            drones=str(drones), repeat=str(r),
                                            mean_ms=str(float(drones))))
            rows.append(_throughput_row(backend='cpu', search='grid',
                                        drones=str(drones), repeat='aggregate',
                                        mean_ms='999999.0'))
        series = figures.throughput_series(rows, [])
        points = series[('cpu', 'grid')]
        self.assertEqual([p.drone_count for p in points], [100, 1000])
        self.assertEqual(points[0].mean_ms, 100.0)

    def test_telemetry_pairs_by_requested_backend_not_backend(self):
        # The telemetry-off arm never writes a metrics sidecar, so its
        # resolved `backend` column stays at the requested label ('gpu'),
        # not the resolved one ('cuda') the telemetry-on arm records.
        on_rows = [_telemetry_row(requested_backend='gpu', backend='cuda',
                                  drone_count='500', wall_seconds=str(v))
                   for v in (1.0, 1.1)]
        off_rows = [_telemetry_row(requested_backend='gpu', backend='gpu',
                                   drone_count='500', wall_seconds=str(v))
                    for v in (0.5, 0.6)]
        groups = figures.telemetry_pairs(on_rows, off_rows, backends=('gpu',),
                                         drone_counts=(500,))
        self.assertEqual([(b, n, label) for b, n, label, _ in groups],
                         [('gpu', 500, 'on'), ('gpu', 500, 'off')])
        self.assertEqual(groups[0][3], [1.0, 1.1])
        self.assertEqual(groups[1][3], [0.5, 0.6])

    def test_telemetry_pairs_skips_a_non_success_run(self):
        on_rows = [_telemetry_row(requested_backend='cpu', drone_count='100',
                                  status='crash', wall_seconds='9.0')]
        groups = figures.telemetry_pairs(on_rows, [], backends=('cpu',),
                                         drone_counts=(100,))
        self.assertEqual(groups, [])


class Guards(unittest.TestCase):
    def test_source_outside_evidence_tree_is_rejected(self):
        with self.assertRaises(ValueError):
            figures.require_committed_source('docs/other/foo.csv')

    def test_source_missing_on_disk_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            with mock.patch.object(figures, 'REPO_ROOT', root):
                with self.assertRaises(ValueError):
                    figures.require_committed_source('docs/evidence/missing.csv')

    def test_untracked_source_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root/'docs'/'evidence').mkdir(parents=True)
            (root/'docs'/'evidence'/'untracked.csv').write_text(
                'a,b\n1,2\n', encoding='utf-8')
            self.assertEqual(_git(['init', '-q'], root).returncode, 0)
            with mock.patch.object(figures, 'REPO_ROOT', root):
                with self.assertRaises(ValueError):
                    figures.require_committed_source('docs/evidence/untracked.csv')

    def test_committed_source_is_accepted(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root/'docs'/'evidence').mkdir(parents=True)
            (root/'docs'/'evidence'/'tracked.csv').write_text(
                'a,b\n1,2\n', encoding='utf-8')
            self.assertEqual(_git(['init', '-q'], root).returncode, 0)
            self.assertEqual(
                _git(['add', 'docs/evidence/tracked.csv'], root).returncode, 0)
            with mock.patch.object(figures, 'REPO_ROOT', root):
                self.assertEqual(
                    figures.require_committed_source('docs/evidence/tracked.csv'),
                    'docs/evidence/tracked.csv')


class EndToEnd(unittest.TestCase):
    @unittest.skipUnless(matplotlib_available(), 'matplotlib is not installed')
    def test_cli_writes_every_figure_as_pdf_and_a_caption_naming_its_sources(self):
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary)/'figures'
            tool = Path(__file__).resolve().parent/'p5_figures.py'
            result = subprocess.run(
                [sys.executable, str(tool), '--output', str(output)],
                capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)

            produced = sorted(path.name for path in output.glob('*.pdf'))
            self.assertEqual(produced, sorted(f.name+'.pdf' for f in figures.FIGURES))
            for path in output.glob('*.pdf'):
                self.assertEqual(path.read_bytes()[:5], b'%PDF-', path)
            self.assertEqual(list(output.glob('*.png')), [])

            captions = (output/'captions.md').read_text(encoding='utf-8')
            for figure in figures.FIGURES:
                self.assertIn(figure.name+'.pdf', captions)
                for source in figure.sources:
                    # Rule 3: every figure names the CSVs it was drawn from.
                    self.assertIn(source, captions)
            self.assertNotIn('assets/', captions)

    @unittest.skipUnless(matplotlib_available(), 'matplotlib is not installed')
    def test_build_all_returns_the_paths_it_wrote(self):
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary)/'figures'
            written = figures.build_all(figures.FIGURES, output)
            self.assertEqual(sorted(path.name for path in written),
                             sorted(f.name+'.pdf' for f in figures.FIGURES))
            for path in written:
                self.assertTrue(path.is_file(), path)
                self.assertEqual(path.suffix, '.pdf')


class SharedProcessSafety(unittest.TestCase):
    """The save-callback route (not a monkeypatch) means p5_figures must
    leave p4_figures' own default behaviour untouched, even when both run
    back to back in the same interpreter -- the exact scenario a global
    `p4_figures._save` reassignment would have silently broken (P4's own PNG
    regeneration would start emitting .pdf files at .png paths).
    """

    @unittest.skipUnless(matplotlib_available(), 'matplotlib is not installed')
    def test_p4_figures_default_save_is_unaffected_after_p5_renders(self):
        import p4_figures
        import test_p4_figures

        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)

            # Render through p5_figures first, in this same process, to
            # exercise whatever call path might leave shared state dirty.
            p5_output = root/'p5-output'
            figures.build_all(figures.FIGURES, p5_output)
            self.assertTrue(any(p5_output.glob('*.pdf')))

            # p4_figures.write_figures, run immediately after in the same
            # process with no argument redirecting its save behaviour, must
            # still default to PNG.
            aggregate = test_p4_figures.EndToEnd().build_tree(root)
            p4_output = aggregate/'figures'
            p4_figures.write_figures(aggregate, p4_output)

            produced = sorted(path.name for path in p4_output.glob('*.png'))
            self.assertEqual(produced,
                             sorted(f.name+'.png' for f in p4_figures.FIGURES))
            self.assertEqual(list(p4_output.glob('*.pdf')), [])


if __name__ == '__main__':
    unittest.main()
