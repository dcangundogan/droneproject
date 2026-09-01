"""Hand-derived fixtures; all synthetic artifacts live in a temporary tree."""

import csv
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import p4_figures as figures


def matplotlib_available():
    # The reductions are stdlib-only and always testable; only rendering needs
    # a plotting stack, so a machine without one skips rather than fails.
    try:
        import matplotlib  # noqa: F401
    except ImportError:
        return False
    return True


CELL_FIELDS =('block', 'backend', 'drone_count', 'scenario', 'neighbor_search',
               'controller', 'formation_spacing', 'telemetry', 'outcome',
               'n_attempted', 'n_included', 'n_skipped', 'n_values', 'mean',
               'stddev', 'ci95_t_low', 'ci95_t_high', 'wilson_low', 'wilson_high',
               's6_exact_samples', 's6_nonexact_samples', 's6_exact_fraction',
               's1_steps_gated', 's1_step_count', 'status')
RUN_FIELDS = ('source_index', 'run_id', 'seed', 'block', 'backend', 'drone_count',
              'scenario', 'neighbor_search', 'controller', 'formation_spacing',
              'telemetry', 's1_completed', 's1_completion_time', 's2a_crashes',
              's2b_contacts', 's3_formation_error', 's4_deadlock',
              's5_mean_path_length', 's6_separation_floor', 'status')
CONTRAST_FIELDS = ('block', 'backend', 'drone_count', 'scenario', 'neighbor_search',
                   'controller', 'formation_spacing', 'telemetry', 'configuration',
                   'reference_controller', 'outcome', 'welch_difference',
                   'welch_ci_low', 'welch_ci_high', 'primary_p', 'family',
                   'holm_rank', 'holm_threshold', 'holm_significant', 'status')


def write_csv(path, fields, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, 'w', encoding='utf-8', newline='\n') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction='ignore',
                                lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def cell(**overrides):
    row = dict.fromkeys(CELL_FIELDS, '')
    row.update(block='A', backend='cpu', drone_count='100', scenario='patrol',
               neighbor_search='grid', controller='apf-full',
               formation_spacing='10.8', telemetry='on', status='success')
    row.update(overrides)
    return row


def run(**overrides):
    row = dict.fromkeys(RUN_FIELDS, '')
    row.update(block='B', backend='cuda', drone_count='100', scenario='patrol',
               neighbor_search='grid', controller='apf-full',
               formation_spacing='10.8', telemetry='on', status='success')
    row.update(overrides)
    return row


def contrast(**overrides):
    row = dict.fromkeys(CONTRAST_FIELDS, '')
    row.update(block='B', backend='cuda', drone_count='pooled', scenario='patrol',
               neighbor_search='grid', controller='apf-no-tangent',
               formation_spacing='10.8', telemetry='on',
               configuration='patrol-dense', reference_controller='apf-full',
               family='confirmatory', status='success')
    row.update(overrides)
    return row


class Guards(unittest.TestCase):
    def test_output_must_be_under_the_aggregate_tree(self):
        with tempfile.TemporaryDirectory() as temporary:
            outside = Path(temporary)/'docs'/'evidence'/'p4-raw'/'figures'
            with self.assertRaises(ValueError):
                figures.require_aggregate(outside)

    def test_output_under_the_aggregate_tree_is_accepted(self):
        with tempfile.TemporaryDirectory() as temporary:
            inside = Path(temporary)/'docs'/'evidence'/'p4-aggregate'/'figures'
            self.assertEqual(figures.require_aggregate(inside), inside)

    def test_c17_rejects_any_rendered_asset_source(self):
        # Claim C17 blocks any figure containing assets/ content.
        with self.assertRaises(ValueError):
            figures.require_csv_sources(('block-a/cell-summary.csv', 'assets/drone.glb'))

    def test_c17_accepts_aggregate_csv_sources(self):
        sources = ('block-a/cell-summary.csv', 'campaign/contrasts.csv')
        self.assertEqual(figures.require_csv_sources(sources), sources)


class Reductions(unittest.TestCase):
    def test_scalability_orders_by_n_and_keeps_student_t_bounds(self):
        rows = [
            cell(backend='cpu', drone_count='1000', outcome='s5_mean_path_length',
                 n_included='10', mean='2.0', ci95_t_low='1.5', ci95_t_high='2.5'),
            cell(backend='cpu', drone_count='100', outcome='s5_mean_path_length',
                 n_included='10', mean='1.0', ci95_t_low='0.5', ci95_t_high='1.5'),
            cell(backend='cuda', drone_count='100', outcome='s5_mean_path_length',
                 n_included='10', mean='1.1', ci95_t_low='0.6', ci95_t_high='1.6'),
            # A different outcome and a non-success cell must both be ignored.
            cell(backend='cpu', drone_count='100', outcome='s2b_contacts',
                 n_included='10', mean='9.0', ci95_t_low='8.0', ci95_t_high='10.0'),
            cell(backend='cpu', drone_count='500', outcome='s5_mean_path_length',
                 n_included='0', mean='', status='unavailable'),
        ]
        series = figures.scalability(rows, 's5_mean_path_length', block='A')
        self.assertEqual(sorted(series), ['cpu', 'cuda'])
        self.assertEqual([point.drone_count for point in series['cpu']], [100, 1000])
        self.assertEqual(series['cpu'][0].mean, 1.0)
        self.assertEqual(series['cpu'][0].low, 0.5)
        self.assertEqual(series['cpu'][1].high, 2.5)
        self.assertEqual([point.drone_count for point in series['cuda']], [100])

    def test_scalability_drops_a_cell_with_no_interval(self):
        rows = [cell(outcome='s6_separation_floor', n_included='10', mean='1.0',
                     ci95_t_low='', ci95_t_high='')]
        self.assertEqual(figures.scalability(rows, 's6_separation_floor', block='A'), {})

    def test_distributions_group_in_the_requested_order(self):
        rows = [
            run(controller='apf-naive', s5_mean_path_length='3.0'),
            run(controller='apf-full', s5_mean_path_length='1.0'),
            run(controller='apf-full', s5_mean_path_length='2.0'),
            # Excluded: wrong block, wrong scenario, blank value.
            run(controller='apf-full', block='C', s5_mean_path_length='99.0'),
            run(controller='apf-full', scenario='survey', s5_mean_path_length='99.0'),
            run(controller='apf-full', s5_mean_path_length=''),
        ]
        groups = figures.distributions(
            rows, 's5_mean_path_length', order=('apf-full', 'apf-naive'),
            block='B', scenario='patrol')
        self.assertEqual([label for label, _ in groups], ['apf-full', 'apf-naive'])
        self.assertEqual(groups[0][1], [1.0, 2.0])
        self.assertEqual(groups[1][1], [3.0])

    def test_distributions_omit_a_group_with_no_samples(self):
        rows = [run(controller='apf-full', s2b_contacts='4')]
        groups = figures.distributions(rows, 's2b_contacts',
                                       order=('apf-full', 'apf-naive'),
                                       block='B', scenario='patrol')
        self.assertEqual([label for label, _ in groups], ['apf-full'])

    def test_forest_keeps_only_the_named_configuration_and_flags_holm(self):
        rows = [
            contrast(configuration='patrol-dense', controller='apf-no-tangent',
                     outcome='s2b_contacts', welch_difference='77.4',
                     welch_ci_low='51.2', welch_ci_high='103.7',
                     holm_rank='6', holm_significant='1'),
            contrast(configuration='patrol-dense', controller='apf-naive',
                     outcome='s2b_contacts', welch_difference='39.8',
                     welch_ci_low='17.8', welch_ci_high='61.8',
                     holm_rank='15', holm_significant='0'),
            contrast(configuration='survey-dense', controller='apf-naive',
                     outcome='s2b_contacts', welch_difference='1.0',
                     welch_ci_low='0.0', welch_ci_high='2.0',
                     holm_rank='30', holm_significant='0'),
            # Exploratory rows are never part of the confirmatory forest.
            contrast(configuration='N-wise', family='exploratory',
                     outcome='s2b_contacts', welch_difference='5.0',
                     welch_ci_low='4.0', welch_ci_high='6.0'),
        ]
        entries = figures.forest(rows, 's2b_contacts', 'patrol-dense')
        self.assertEqual([e.controller for e in entries],
                         ['apf-no-tangent', 'apf-naive'])
        self.assertTrue(entries[0].significant)
        self.assertFalse(entries[1].significant)
        self.assertEqual(entries[0].difference, 77.4)

    def test_forest_skips_a_comparison_without_an_interval(self):
        rows = [contrast(configuration='patrol-dense', outcome='s2b_contacts',
                         welch_difference='', welch_ci_low='', welch_ci_high='',
                         status='incomplete_configuration')]
        self.assertEqual(figures.forest(rows, 's2b_contacts', 'patrol-dense'), [])

    def test_dilution_uses_n_wise_rows_ordered_by_drone_count(self):
        rows = [
            contrast(configuration='N-wise', family='exploratory',
                     controller='apf-no-tangent', drone_count='2000',
                     outcome='s2b_contacts', welch_difference='4.0',
                     welch_ci_low='3.0', welch_ci_high='5.0'),
            contrast(configuration='N-wise', family='exploratory',
                     controller='apf-no-tangent', drone_count='100',
                     outcome='s2b_contacts', welch_difference='40.0',
                     welch_ci_low='30.0', welch_ci_high='50.0'),
            # Pooled confirmatory rows carry no N and must not be plotted.
            contrast(configuration='patrol-dense', controller='apf-no-tangent',
                     drone_count='pooled', outcome='s2b_contacts',
                     welch_difference='9.0', welch_ci_low='8.0', welch_ci_high='10.0'),
        ]
        series = figures.dilution(rows, 's2b_contacts', ('apf-no-tangent',),
                                  block='B', scenario='patrol')
        self.assertEqual([p.drone_count for p in series['apf-no-tangent']], [100, 2000])
        self.assertEqual(series['apf-no-tangent'][0].difference, 40.0)


class EndToEnd(unittest.TestCase):
    def build_tree(self, root):
        aggregate = root/'docs'/'evidence'/'p4-aggregate'
        counts = (100, 500, 1000, 2000)
        controllers = ('apf-full', 'apf-no-tangent', 'apf-no-lookahead',
                       'apf-no-closing-rate', 'apf-naive')
        outcomes = ('s5_mean_path_length', 's2b_contacts', 's6_separation_floor')

        cells = []
        for backend in ('cpu', 'cuda'):
            for index, count in enumerate(counts):
                for outcome in outcomes:
                    base = 1.0+index
                    cells.append(cell(block='A', backend=backend,
                                      drone_count=str(count), outcome=outcome,
                                      n_included='10', mean=str(base),
                                      ci95_t_low=str(base-0.5),
                                      ci95_t_high=str(base+0.5)))
        write_csv(aggregate/'block-a'/'cell-summary.csv', CELL_FIELDS, cells)

        runs = []
        for block, scenario, spacing in (('B', 'patrol', '10.8'),
                                         ('B', 'survey', '10.8'),
                                         ('C', 'patrol', 'automatic')):
            for controller in controllers:
                for count in counts:
                    for seed in range(1001, 1011):
                        runs.append(run(block=block, scenario=scenario,
                                        formation_spacing=spacing,
                                        controller=controller,
                                        drone_count=str(count), seed=str(seed),
                                        s5_mean_path_length=str(10.0+seed % 7),
                                        s2b_contacts=str(seed % 5),
                                        s6_separation_floor=str(0.3+(seed % 3)/100)))
        for name in ('block-b', 'block-c', 'campaign'):
            write_csv(aggregate/name/'run-outcomes.csv', RUN_FIELDS, runs)

        contrasts = []
        for configuration, scenario in (('patrol-dense', 'patrol'),
                                        ('survey-dense', 'survey'),
                                        ('patrol-dense-stress', 'patrol')):
            for controller in controllers[1:]:
                for outcome in outcomes:
                    contrasts.append(contrast(
                        configuration=configuration, scenario=scenario,
                        controller=controller, outcome=outcome,
                        welch_difference='2.0', welch_ci_low='1.0',
                        welch_ci_high='3.0', primary_p='0.001', holm_rank='1',
                        holm_threshold='0.00139', holm_significant='1'))
        for controller in controllers[1:]:
            for count in counts:
                for outcome in outcomes:
                    contrasts.append(contrast(
                        configuration='N-wise', family='exploratory',
                        controller=controller, drone_count=str(count),
                        outcome=outcome, welch_difference='2.0',
                        welch_ci_low='1.0', welch_ci_high='3.0'))
        write_csv(aggregate/'campaign'/'contrasts.csv', CONTRAST_FIELDS, contrasts)
        write_csv(aggregate/'block-b'/'contrasts.csv', CONTRAST_FIELDS, contrasts)
        return aggregate

    @unittest.skipUnless(matplotlib_available(), 'matplotlib is not installed')
    def test_cli_writes_every_figure_and_a_caption_naming_its_sources(self):
        with tempfile.TemporaryDirectory() as temporary:
            aggregate = self.build_tree(Path(temporary))
            output = aggregate/'figures'
            tool = Path(__file__).resolve().parent/'p4_figures.py'
            result = subprocess.run(
                [sys.executable, str(tool), '--aggregate', str(aggregate),
                 '--output', str(output)],
                capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)

            produced = sorted(path.name for path in output.glob('*.png'))
            self.assertEqual(produced, sorted(f.name+'.png' for f in figures.FIGURES))

            captions = (output/'captions.md').read_text(encoding='utf-8')
            for figure in figures.FIGURES:
                self.assertIn(figure.name+'.png', captions)
                for source in figure.sources:
                    # Rule 3: every figure names the CSVs it was drawn from.
                    self.assertIn(source, captions)
            self.assertNotIn('assets/', captions)

    def test_cli_refuses_to_write_outside_the_aggregate_tree(self):
        with tempfile.TemporaryDirectory() as temporary:
            aggregate = self.build_tree(Path(temporary))
            tool = Path(__file__).resolve().parent/'p4_figures.py'
            result = subprocess.run(
                [sys.executable, str(tool), '--aggregate', str(aggregate),
                 '--output', str(Path(temporary)/'docs'/'evidence'/'p4-raw'/'figures')],
                capture_output=True, text=True)
            self.assertEqual(result.returncode, 2)
            self.assertIn('p4-aggregate', result.stderr)

    def test_every_declared_figure_source_is_an_aggregate_csv(self):
        for figure in figures.FIGURES:
            self.assertTrue(figure.sources, figure.name)
            for source in figure.sources:
                self.assertTrue(source.endswith('.csv'), source)
                self.assertNotIn('assets', source)
                self.assertNotIn('..', source)


if __name__ == '__main__':
    unittest.main()
