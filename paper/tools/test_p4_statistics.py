"""Hand-derived fixtures; all synthetic artifacts live in a temporary tree."""

import csv
from fractions import Fraction
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import aggregate_metrics
import p4_statistics as stats


class Statistics(unittest.TestCase):
    def test_wilson_endpoints_and_middle(self):
        # z=1.959963984540054; at k=0, upper=z^2/(30+z^2).
        low, high = stats.wilson_interval(0, 30)
        self.assertEqual(low, 0.0)
        self.assertAlmostEqual(high, 0.113513393174, places=11)
        low, high = stats.wilson_interval(30, 30)
        self.assertAlmostEqual(low, 0.886486606826, places=11)
        self.assertEqual(high, 1.0)
        # At k=n/2: 1/2 +/- z/(2*sqrt(n+z^2)).
        half = 1.959963984540054 / (2 * math.sqrt(33.841458820694124))
        self.assertAlmostEqual(stats.wilson_interval(15, 30)[0], 0.5-half)
        self.assertAlmostEqual(stats.wilson_interval(15, 30)[1], 0.5+half)

    def test_welch_hand_calculation_and_published_t_table(self):
        result = stats.welch([1, 2, 3, 4, 5], [3, 4, 5, 6, 7])
        self.assertEqual(result.difference, -2.0)
        self.assertEqual(result.standard_error, 1.0)
        self.assertEqual(result.degrees_of_freedom, 8.0)
        self.assertEqual(result.t_statistic, -2.0)
        # NIST: https://www.itl.nist.gov/div898/handbook/eda/section3/eda3672.htm
        # df=8, two-sided 95%: t=2.306 (published precision).
        self.assertAlmostEqual(result.ci_low, -4.306, delta=0.0005)
        self.assertAlmostEqual(result.ci_high, 0.306, delta=0.0005)
        # Integrating (1-u^2)^3 gives I_(2/3)(4,1/2) exactly.
        s = 1 / math.sqrt(3)
        p = 1 - (35*s - 35*s**3 + 21*s**5 - 5*s**7) / 16
        self.assertAlmostEqual(result.p_value, p, places=13)

    def test_welch_unequal_variances_preserve_fractional_df(self):
        # Variances 1 and 20/3; SE^2=1/3+5/3=2; df=216/53.
        result = stats.welch([1, 2, 3], [2, 4, 6, 8])
        self.assertEqual(result.difference, -3.0)
        self.assertEqual(result.standard_error, math.sqrt(2))
        self.assertEqual(result.degrees_of_freedom, 216/53)

    def test_welch_identical_constant_and_insufficient_samples(self):
        self.assertEqual(stats.welch([1, 2, 3], [1, 2, 3]).p_value, 1.0)
        same = stats.welch([2, 2], [2, 2])
        self.assertEqual((same.difference, same.ci_low, same.ci_high, same.p_value),
                         (0.0, 0.0, 0.0, 1.0))
        different = stats.welch([2, 2], [3, 3])
        self.assertEqual((different.difference, different.p_value), (-1.0, 0.0))
        for a, b in (([], [1, 2]), ([1], [1, 2])):
            with self.assertRaises(ValueError):
                stats.welch(a, b)

    def test_fraction_accumulation_survives_cancellation(self):
        # Exact mean is 1/3, even though left-to-right binary addition loses 1.
        result = stats.welch([1e16, 1, -1e16], [0, 0, 0])
        self.assertEqual(result.difference, 1/3)
        self.assertEqual(result.standard_error, math.sqrt(float(
            Fraction(10**32, 3) + Fraction(1, 9))))

    def test_newcombe_uses_opposing_wilson_widths(self):
        # Method 10: d +/- sqrt(opposing squared Wilson widths).
        # doi:10.1002/(SICI)1097-0258(19980430)17:8<873::AID-SIM779>3.0.CO;2-I
        low, high = stats.newcombe(0, 30, 30, 30)
        self.assertEqual(low, -1.0)
        self.assertAlmostEqual(high, -1 + math.sqrt(2)*0.113513393174, places=11)
        low, high = stats.newcombe(0, 30, 0, 30)
        self.assertAlmostEqual(low, -0.113513393174, places=11)
        self.assertAlmostEqual(high, 0.113513393174, places=11)

    def test_newcombe_inversion_p_value(self):
        # For p1=0,p2=1,n1=n2=2: z^2=2/(sqrt(2)-1) at zero endpoint.
        expected = math.erfc(math.sqrt(1/(math.sqrt(2)-1)))
        self.assertAlmostEqual(stats.newcombe_p_value(0, 2, 2, 2), expected, places=13)
        self.assertEqual(stats.newcombe_p_value(1, 2, 1, 2), 1.0)

    def test_mann_whitney_exact_hand_enumeration(self):
        # There are C(6,3)=20 labelings; two are fully separated.
        result = stats.mann_whitney_u([1, 2, 3], [4, 5, 6])
        self.assertEqual((result.u, result.p_value), (0.0, 0.1))
        # Ranks 1+3+5=9, minus 3*4/2=6 -> U=3 (not 2 in plan snippet).
        # U=0,1,2,3 have 1,1,2,3 labelings: two tails total 14/20.
        result = stats.mann_whitney_u([1, 3, 5], [2, 4, 6])
        self.assertEqual((result.u, result.p_value), (3.0, 0.7))
        self.assertEqual(stats.mann_whitney_u([1, 1], [1, 2]).p_value, 1.0)
        self.assertEqual(stats.mann_whitney_u([1, 1], [1, 1]).p_value, 1.0)

    def test_mann_whitney_normal_tie_and_continuity_corrections(self):
        # n1=n2=10, U=0, variance=100*21/12=175, continuity=0.5.
        result = stats.mann_whitney_u(list(range(10)), list(range(10, 20)))
        self.assertEqual(result.u, 0.0)
        self.assertAlmostEqual(result.p_value, math.erfc(49.5/math.sqrt(350)))
        # Two ties of size 10: variance=100/12*(21-1980/380).
        result = stats.mann_whitney_u([0]*10, [1]*10)
        self.assertAlmostEqual(result.p_value,
                               math.erfc(49.5/math.sqrt(2*(100/12)*(21-1980/380))))

    def test_holm_rejects_in_rank_order_and_stops(self):
        # All four in the plan example pass: .02 < .025, .04 < .05.
        self.assertEqual(stats.holm_bonferroni([.04, .001, .02, .01], .05),
                         [True, True, True, True])
        # .03 > .025 stops rejection even though .04 < .05.
        self.assertEqual(stats.holm_bonferroni([.04, .001, .03, .01], .05),
                         [False, True, False, True])
        self.assertEqual(stats.holm_bonferroni([], .05), [])
        self.assertEqual(stats.holm_bonferroni([.025, .025], .05), [True, True])

    def test_invalid_statistical_inputs_fail_explicitly(self):
        for k, n in ((0, 0), (-1, 2), (3, 2), (1.5, 2)):
            with self.assertRaises(ValueError):
                stats.wilson_interval(k, n)
        with self.assertRaises(ValueError):
            stats.mann_whitney_u([], [1])
        for bad in (float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                stats.welch([bad, 1], [2, 3])
            with self.assertRaises(ValueError):
                stats.mann_whitney_u([bad], [1])
            with self.assertRaises(ValueError):
                stats.holm_bonferroni([bad], .05)


def write_csv(path, fields, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, 'w', encoding='utf-8', newline='\n') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def read_csv(path):
    with open(path, encoding='utf-8', newline='') as stream:
        return list(csv.DictReader(stream))


class Campaign(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.index = self.root / 'raw' / 'index.csv'
        self.output = self.root / 'docs' / 'evidence' / 'p4-aggregate'
        self.rows = []

    def add_run(self, status='success', seed=1001, controller='apf-full',
                count=100, scenario='patrol', block='B', samples=None, **updates):
        run_id = 'run-{}'.format(len(self.rows))
        row = dict(run_id=run_id, seed=str(seed), controller=controller,
                   drone_count=str(count), scenario=scenario, backend='cuda',
                   neighbor_search='grid', formation_spacing='10.8', block=block,
                   telemetry='on', status=status, process_exit_code='0',
                   metrics_path=run_id+'/metrics.csv', manifest_path=run_id+'/manifest.json',
                   stdout_path=run_id+'/stdout.log', stderr_path=run_id+'/stderr.log',
                   failure_reason='')
        row.update(updates)
        self.rows.append(row)
        if status in ('timeout', 'failed', 'process_failed', 'skipped'):
            return row
        fields = aggregate_metrics.RAW_FIELDS_BY_SCHEMA[aggregate_metrics.RAW_SCHEMA]
        terminal = {field: '0' for field in fields}
        terminal.update({key: row[key] for key in (
            'run_id', 'seed', 'backend', 'neighbor_search', 'drone_count', 'scenario')})
        # A successful fixture reaches every gate. S1 is satisfied by gates,
        # not by surviving to the horizon.
        terminal.update(schema_version=aggregate_metrics.RAW_SCHEMA,
                        sample_time='220', state_time='220',
                        minimum_separation='0.654', minimum_separation_status='exact',
                        average_formation_error='3', mean_path_length='10',
                        scenario_step_count='7', scenario_steps_gated='7',
                        completion_status='completed', completion_time='220')
        raw = [dict(terminal, **sample) for sample in (samples or [{}])]
        write_csv(self.index.parent / row['metrics_path'], fields, raw)
        manifest = dict(schema='p2-metadata-v1', run_id=run_id, run_status='success',
                        failure_reason='', raw_csv_schema=aggregate_metrics.RAW_SCHEMA,
                        raw_csv_path='metrics.csv',
                        row_count=len(raw), dropped_count=0, final_simulated_time=220,
                        configuration={key: row[key] for key in (
                            'backend', 'drone_count', 'scenario', 'seed', 'neighbor_search',
                            'controller', 'formation_spacing')})
        with open(self.index.parent / row['manifest_path'], 'w',
                  encoding='utf-8', newline='\n') as stream:
            json.dump(manifest, stream)
        return row

    def save_index(self):
        write_csv(self.index, list(self.rows[0]), self.rows)

    def generate(self):
        self.save_index()
        stats.write_statistics([self.index], self.output)
        return read_csv(self.output / 'run-outcomes.csv')

    def test_spacing_survives_the_float32_round_trip(self):
        # The runner records the spacing it asked for and the binary records it
        # after a float round trip, so 10.8 comes back as 10.8000002. Comparing
        # them as text rejected every spacing not exactly representable.
        self.assertTrue(stats._spacing_matches('10.8', '10.8000002'))
        self.assertTrue(stats._spacing_matches('6', '6'))
        self.assertTrue(stats._spacing_matches('automatic', 'automatic'))
        self.assertFalse(stats._spacing_matches('10.8', '6'))
        self.assertFalse(stats._spacing_matches('automatic', '10.8'))
        self.assertFalse(stats._spacing_matches('10.8', 'automatic'))
        self.assertFalse(stats._spacing_matches('10.8', ''))

    def test_s1_is_not_satisfied_by_running_the_clock_out(self):
        # The Block 0 probe found every step advancing on its timeout rather
        # than on its gate, while completion_status still read "completed".
        # A run that reached no gate is not a successful mission.
        self.add_run('success', samples=[dict(scenario_steps_gated='0')])
        rows = self.generate()
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0]['s1_completed'], '0')
        self.assertEqual(rows[0]['s1_steps_gated'], '0')
        self.assertEqual(rows[0]['s1_step_count'], '7')
        # It is reclassified as a mission_incomplete outcome, which section 7
        # keeps in the sample as an S1 failure rather than excluding it.
        self.assertEqual(rows[0]['status'], 'mission_incomplete')
        excluded = read_csv(self.output / 'excluded-runs.csv')
        self.assertEqual(excluded, [])

    def test_s1_needs_every_step_gated_not_merely_some(self):
        self.add_run('success', samples=[dict(scenario_steps_gated='6')])
        rows = self.generate()
        self.assertEqual(rows[0]['s1_completed'], '0')

    def test_timeout_excluded_but_incomplete_retained_end_to_end_cli(self):
        self.add_run('timeout', backend='gpu', failure_reason='wall-clock limit exceeded')
        self.add_run('mission_incomplete', seed=1002, samples=[
            dict(completion_status='unfinished', completion_time='unavailable')])
        self.save_index()
        before = {p: hashlib.sha256(p.read_bytes()).hexdigest()
                  for p in self.index.parent.rglob('*') if p.is_file()}
        command = [sys.executable, str(Path(stats.__file__).resolve()),
                   '--index', str(self.index), '--output', str(self.output)]
        result = subprocess.run(command, cwd=self.root, capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        runs = read_csv(self.output / 'run-outcomes.csv')
        self.assertEqual(len(runs), 1)
        self.assertEqual((runs[0]['status'], runs[0]['s1_completed']),
                         ('mission_incomplete', '0'))
        excluded = read_csv(self.output / 'excluded-runs.csv')
        self.assertEqual([(r['status'], r['reason']) for r in excluded],
                         [('timeout', 'wall-clock limit exceeded')])
        cells = read_csv(self.output / 'cell-summary.csv')
        self.assertTrue(cells)
        for cell in cells:
            self.assertEqual((cell['n_attempted'], cell['n_included']), ('2', '1'))
        first_bytes = {p.name: p.read_bytes() for p in self.output.iterdir()}
        self.assertEqual(subprocess.run(command, cwd=self.root, capture_output=True).returncode, 0)
        for path in self.output.iterdir():
            self.assertEqual(path.read_bytes(), first_bytes[path.name])
            self.assertNotIn(b'\r', path.read_bytes())
            self.assertNotIn(str(self.root).encode(), path.read_bytes())
        self.assertEqual(before, {p: hashlib.sha256(p.read_bytes()).hexdigest() for p in before})

    def test_outcomes_reduce_all_samples_and_keep_failure_gates_separate(self):
        self.add_run(samples=[dict(deadlock='1', cumulative_crashes='2',
                                  minimum_separation='0.7'),
                              dict(deadlock='0', cumulative_crashes='2',
                                   cumulative_conservative_contacts='9',
                                   minimum_separation='0.01', minimum_separation_status='limited')])
        row = self.generate()[0]
        self.assertEqual((row['s1_completed'], row['s2a_crashes'], row['s2b_contacts'],
                          row['s3_formation_error'], row['s4_deadlock'],
                          row['s5_mean_path_length']), ('1', '2', '9', '3.0', '1', '10.0'))
        self.assertEqual(row['status'], 'crashed')
        self.assertEqual((row['s2a_pass'], row['s3_pass'], row['s6_pass']), ('0', '1', '1'))
        self.assertEqual((row['s6_separation_floor'], row['s6_exact_fraction']), ('0.7', '0.5'))

    def test_s1_horizon_and_s3_s6_boundaries(self):
        self.add_run()
        self.add_run(seed=1002, samples=[dict(completion_time='220.02',
                                            average_formation_error='3.01',
                                            minimum_separation='0.653')])
        rows = self.generate()
        self.assertEqual((rows[0]['s1_completed'], rows[0]['s3_pass'], rows[0]['s6_pass']),
                         ('1', '1', '1'))
        self.assertEqual((rows[1]['s1_completed'], rows[1]['s3_pass'], rows[1]['s6_pass']),
                         ('0', '0', '0'))

    def test_low_exact_coverage_suppresses_cell_not_exact_run_minimum(self):
        self.add_run(count=2000, samples=[dict(minimum_separation='0.8'),
            dict(minimum_separation='0.01', minimum_separation_status='limited'),
            dict(minimum_separation='unavailable', minimum_separation_status='unavailable')])
        row = self.generate()[0]
        self.assertEqual(row['s6_separation_floor'], '0.8')
        cells = read_csv(self.output / 'cell-summary.csv')
        cell = next(r for r in cells if r['outcome'] == 's6_separation_floor')
        self.assertEqual((cell['status'], cell['mean']), ('separation_not_assessable', ''))
        self.assertEqual((cell['s6_exact_samples'], cell['s6_nonexact_samples']), ('1', '2'))

    def test_cell_exact_fraction_is_sample_weighted(self):
        self.add_run(samples=[{}])
        self.add_run(seed=1002, samples=[dict(minimum_separation_status='limited')]*3)
        self.generate()
        cell = next(r for r in read_csv(self.output/'cell-summary.csv')
                    if r['outcome'] == 's6_separation_floor')
        self.assertEqual(cell['s6_exact_fraction'], '0.25')
        self.assertEqual(cell['status'], 'separation_not_assessable')

    def test_continuous_cell_estimates_use_runs_not_samples(self):
        self.add_run(samples=[dict(mean_path_length='1')]*10)
        self.add_run(seed=1002, samples=[dict(mean_path_length='3')])
        self.generate()
        cell = next(r for r in read_csv(self.output/'cell-summary.csv')
                    if r['outcome'] == 's5_mean_path_length')
        # mean=2, s=sqrt(2), SE=1; NIST df1 t=12.706.
        self.assertEqual(cell['mean'], '2.0')
        self.assertEqual(float(cell['stddev']), math.sqrt(2))
        self.assertAlmostEqual(float(cell['ci95_t_low']), -10.706, delta=.0005)
        self.assertAlmostEqual(float(cell['ci95_t_high']), 14.706, delta=.0005)
        self.assertEqual(cell['n_values'], '2')

    def test_exclusions_and_skipped_not_attempted(self):
        self.add_run('process_failed', failure_reason='exit 7', process_exit_code='7')
        self.add_run('failed', seed=1002, process_exit_code='8')
        self.add_run('skipped', seed=1003, failure_reason='budget')
        self.assertEqual(self.generate(), [])
        self.assertEqual([r['status'] for r in read_csv(self.output/'excluded-runs.csv')],
                         ['process_failed', 'process_failed', 'skipped'])
        for cell in read_csv(self.output/'cell-summary.csv'):
            self.assertEqual((cell['n_attempted'], cell['n_included'], cell['n_skipped']),
                             ('2', '0', '1'))

    def test_fixed_family_and_seed_pairing(self):
        # Identical at five N; +2 at N=100. All six N pooled -> difference 1/3.
        for count in (100, 500, 1000, 2000):
            for seed, path in ((1001, 1), (1002, 3)):
                self.add_run(count=count, seed=seed, samples=[dict(mean_path_length=str(path))])
                self.add_run(count=count, seed=seed, controller='apf-no-tangent',
                             samples=[dict(mean_path_length=str(path+(2 if count == 100 else 0)))])
        # Secondary, sparse, CPU, and N-wise comparisons cannot join the family.
        self.add_run(block='C', controller='apf-no-tangent', formation_spacing='automatic')
        self.add_run(block='C', formation_spacing='automatic')
        self.generate()
        rows = read_csv(self.output/'contrasts.csv')
        family = [r for r in rows if r['family'] == 'confirmatory']
        self.assertEqual(len(family), 36)
        self.assertEqual({r['outcome'] for r in family},
                         {'s5_mean_path_length', 's2b_contacts', 's6_separation_floor'})
        self.assertEqual(len({(r['controller'], r['configuration'], r['outcome']) for r in family}), 36)
        first_rank = next(r for r in family if r['holm_rank'] == '1')
        self.assertEqual(float(first_rank['holm_threshold']), .05/36)
        path = next(r for r in family if r['configuration'] == 'patrol-dense'
                    and r['controller'] == 'apf-no-tangent' and r['outcome'] == 's5_mean_path_length')
        # Four N levels, two seeds each: the +2 offset applies only at N=100,
        # so the paired mean difference is 2/4 over 8 pairs.
        self.assertEqual(float(path['paired_difference']), 0.5)
        self.assertEqual(float(path['welch_difference']), 0.5)
        self.assertEqual(path['n_paired'], '8')
        stress = next(r for r in family if r['configuration'] == 'patrol-dense-stress'
                      and r['controller'] == 'apf-no-tangent' and r['outcome'] == 's5_mean_path_length')
        self.assertEqual(stress['paired_difference'], '0.0')
        # The stress configuration is patrol-dense restricted to N >= 2000.
        # With the ablation blocks capped at N = 2,000 by amendment A6 that is
        # a single N level, so two seeds give two pairs.
        self.assertEqual(stress['n_paired'], '2')
        for row in rows:
            if row['family'] == 'exploratory':
                self.assertEqual((row['holm_rank'], row['holm_threshold'], row['holm_significant']),
                                 ('', '', ''))

    def test_output_aliases_refused_before_any_output_write(self):
        self.add_run()
        self.save_index()
        raw = self.index.parent/self.rows[0]['metrics_path']
        self.output.mkdir(parents=True)
        target = self.output/'excluded-runs.csv'
        os.link(raw, target)
        before = raw.read_bytes()
        with self.assertRaisesRegex(ValueError, 'aliases'):
            stats.write_statistics([self.index], self.output)
        self.assertEqual(raw.read_bytes(), before)
        self.assertFalse((self.output/'run-outcomes.csv').exists())

    def test_output_outside_aggregate_tree_refused(self):
        self.add_run()
        self.save_index()
        with self.assertRaises(ValueError):
            stats.write_statistics([self.index], self.root/'elsewhere')

    def test_output_file_symlink_cannot_escape_aggregate_tree(self):
        self.add_run()
        self.save_index()
        outside = self.root/'outside.csv'
        outside.write_bytes(b'preserve me\n')
        self.output.mkdir(parents=True)
        try:
            os.symlink(outside, self.output/'cell-summary.csv')
        except OSError as error:
            self.skipTest('file symlinks unavailable: {}'.format(error))
        with self.assertRaises(ValueError):
            stats.write_statistics([self.index], self.output)
        self.assertEqual(outside.read_bytes(), b'preserve me\n')
        self.assertFalse((self.output/'run-outcomes.csv').exists())

    def test_producer_run_id_can_repeat_across_ablation_directories(self):
        first = self.add_run()
        second = self.add_run(controller='apf-naive')
        # The producer's run_id omits controller and spacing; the runner
        # scopes identity to those axes and uses separate artifact paths.
        previous = second['run_id']
        second['run_id'] = first['run_id']
        for field in ('metrics_path', 'manifest_path'):
            path = self.index.parent/second[field]
            text = path.read_text(encoding='utf-8').replace(previous, first['run_id'])
            with open(path, 'w', encoding='utf-8', newline='\n') as stream:
                stream.write(text)
        self.assertEqual(len(self.generate()), 2)

    def test_bad_status_and_duplicate_run_are_not_silently_dropped(self):
        self.add_run(status='unrecognised')
        self.save_index()
        with self.assertRaises(ValueError):
            stats.run_outcomes(self.index)
        self.rows[0]['status'] = 'success'
        self.save_index()
        with self.assertRaises(ValueError):
            stats.write_statistics([self.index, self.index], self.output)

    def test_interrupted_manifest_does_not_erase_timeout(self):
        row = self.add_run('timeout', failure_reason='wall-clock limit exceeded')
        manifest = self.index.parent/row['manifest_path']
        manifest.parent.mkdir(parents=True)
        with open(manifest, 'w', encoding='utf-8', newline='\n') as stream:
            stream.write('{')
        self.generate()
        self.assertEqual(read_csv(self.output/'excluded-runs.csv')[0]['status'], 'timeout')

    def test_manifest_failure_reason_excludes_success_index_row(self):
        row = self.add_run()
        manifest = self.index.parent/row['manifest_path']
        data = json.loads(manifest.read_text(encoding='utf-8'))
        data['failure_reason'] = 'recorder failed'
        with open(manifest, 'w', encoding='utf-8', newline='\n') as stream:
            json.dump(data, stream)
        self.assertEqual(self.generate(), [])
        excluded = read_csv(self.output/'excluded-runs.csv')[0]
        self.assertEqual((excluded['status'], excluded['reason']),
                         ('process_failed', 'recorder failed'))

    def test_manifest_ablation_mismatch_refused(self):
        row = self.add_run()
        manifest = self.index.parent/row['manifest_path']
        data = json.loads(manifest.read_text(encoding='utf-8'))
        data['configuration']['controller'] = 'apf-naive'
        with open(manifest, 'w', encoding='utf-8', newline='\n') as stream:
            json.dump(data, stream)
        self.save_index()
        with self.assertRaises(ValueError):
            stats.run_outcomes(self.index)

    def test_unmatched_seed_sets_do_not_receive_inference(self):
        for count in (100, 500, 1000, 2000):
            self.add_run(count=count)
            self.add_run(count=count, seed=1002, controller='apf-no-tangent')
        self.generate()
        for row in read_csv(self.output/'contrasts.csv'):
            if row['controller'] == 'apf-no-tangent' and row['configuration'] != 'survey-dense':
                self.assertEqual(row['status'], 'unmatched_seed_sets')
                self.assertEqual(row['primary_p'], '')
                self.assertEqual(row['holm_significant'], '')

    def test_s6_unassessable_contrast_has_no_numerical_effect(self):
        self.add_run(count=2000, samples=[{},
            dict(minimum_separation_status='limited'), dict(minimum_separation_status='limited')])
        self.add_run(count=2000, controller='apf-no-tangent')
        self.generate()
        row = next(r for r in read_csv(self.output/'contrasts.csv')
                   if r['outcome'] == 's6_separation_floor')
        self.assertEqual(row['status'], 'separation_not_assessable')
        for field in ('paired_difference', 'welch_difference', 'welch_p', 'mannwhitney_p'):
            self.assertEqual(row[field], '')

    def test_binary_contrast_pins_newcombe_and_reserves_missing_family_members(self):
        # S1 became a secondary diagnostic under amendment A5, so this binary
        # contrast is now exploratory. Newcombe still governs it: the method
        # follows the outcome's type, not its place in the family.
        for count in (100, 500, 1000, 2000):
            for seed in (1001, 1002):
                self.add_run(count=count, seed=seed)
                self.add_run(count=count, seed=seed, controller='apf-naive', samples=[
                    dict(completion_status='unfinished', completion_time='unavailable')])
        self.generate()
        row = next(r for r in read_csv(self.output/'contrasts.csv')
                   if r['configuration'] == 'patrol-dense'
                   and r['controller'] == 'apf-naive' and r['outcome'] == 's1_completed')
        self.assertEqual(row['family'], 'exploratory')
        # n1=n2=8 (four N levels, two seeds), successes 0 vs 8. Newcombe zero
        # endpoint at z^2=8/(sqrt(2)-1); p=erfc(z/sqrt(2)). Welch only supports.
        expected_p = math.erfc(math.sqrt(4/(math.sqrt(2)-1)))
        self.assertAlmostEqual(float(row['primary_p']), expected_p, places=13)
        self.assertEqual(row['paired_difference'], '-1.0')
        self.assertEqual(row['newcombe_low'], '-1.0')
        # Exploratory rows carry intervals but no significance claim.
        self.assertEqual(row['holm_significant'], '')
        self.assertEqual(row['holm_rank'], '')

    def test_unequal_exclusions_cannot_turn_N_mix_into_confirmatory_effect(self):
        # No within-N effect exists: low Ns have path=0, stress Ns path=1000.
        # Opposite missingness makes the pooled means differ while every
        # matched effect is zero. That is not ablation evidence.
        for count in (100, 500, 1000, 2000):
            for seed in (1001, 1002):
                for controller in ('apf-full', 'apf-naive'):
                    excluded = seed == 1002 and ((count < 2000) == (controller == 'apf-naive'))
                    self.add_run(count=count, seed=seed, controller=controller,
                                 status='timeout' if excluded else 'success',
                                 samples=[dict(mean_path_length='0' if count < 2000 else '1000')])
        self.generate()
        row = next(r for r in read_csv(self.output/'contrasts.csv')
                   if r['family'] == 'confirmatory' and r['configuration'] == 'patrol-dense'
                   and r['controller'] == 'apf-naive' and r['outcome'] == 's5_mean_path_length')
        self.assertEqual(row['paired_difference'], '0.0')
        self.assertEqual(row['n_paired'], '4')
        self.assertEqual(row['n_included'], '5')
        self.assertEqual(row['n_attempted'], '8')
        self.assertEqual(row['status'], 'unbalanced_configuration')
        self.assertEqual(row['primary_p'], '')
        self.assertEqual(row['holm_significant'], '')

    def test_matched_exclusions_cannot_remove_N_levels_from_confirmation(self):
        for count in (100, 500, 1000, 2000):
            for seed in (1001, 1002):
                for controller, value in (('apf-full', '1'), ('apf-naive', '2')):
                    self.add_run(count=count, seed=seed, controller=controller,
                                 status='timeout' if count >= 2000 else 'success',
                                 samples=[dict(mean_path_length=value)])
        self.generate()
        row = next(r for r in read_csv(self.output/'contrasts.csv')
                   if r['family'] == 'confirmatory' and r['configuration'] == 'patrol-dense'
                   and r['controller'] == 'apf-naive' and r['outcome'] == 's5_mean_path_length')
        self.assertEqual(row['paired_difference'], '1.0')
        self.assertEqual(row['status'], 'incomplete_configuration')
        self.assertEqual(row['primary_p'], '')
        self.assertEqual(row['holm_significant'], '')


if __name__ == '__main__':
    unittest.main()
