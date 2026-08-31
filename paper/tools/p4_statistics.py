#!/usr/bin/env python3
"""P4 statistics for ablations of a single APF controller family.

Reads immutable block indexes and raw metrics; writes only derived CSVs under
docs/evidence/p4-aggregate/. No simulations or measurements are performed.
Methods and thresholds follow docs/p4-campaign-design.md sections 4, 6 and 7.
Repeat --index for multiple blocks. --output selects the aggregate directory
(or a child directory), never a raw file. All emitted paths are relative to it.
"""

from __future__ import annotations

import argparse
from collections import defaultdict
import csv
from dataclasses import dataclass
from fractions import Fraction
from itertools import combinations
import json
import math
import os
from pathlib import Path
import re

from aggregate_metrics import (
    RAW_FIELDS_BY_SCHEMA, RAW_SCHEMA, METADATA_SCHEMA, exact_mean, exact_sample_variance,
    regularised_incomplete_beta, sample_stdev, student_t_half_width,
    student_t_quantile_975,
)


Z975 = 1.959963984540054
EXACT_FRACTION_FLOOR = Fraction(1, 2)
ABLATIONS = ('apf-no-tangent', 'apf-no-lookahead', 'apf-no-closing-rate', 'apf-naive')
# Amendment A5, 2026-08-31. S1 and S4 are constant by construction -- the
# scenario completion gate is all-or-nothing and cannot close while APF
# repulsion holds neighbours apart -- so a contrast on them has no variance to
# test. They are retained and reported as secondary diagnostics. The
# confirmatory family uses the three continuous outcomes that were measured to
# vary and that express what the ablated terms are for.
PRIMARY = ('s5_mean_path_length', 's2b_contacts', 's6_separation_floor')
OUTCOMES = ('s1_completed', 's1_completion_time', 's2a_crashes', 's2b_contacts',
            's3_formation_error', 's4_deadlock', 's5_mean_path_length',
            's6_separation_floor')
BINARY = {'s1_completed', 's4_deadlock'}
EXCLUDED = {'timeout', 'process_failed', 'skipped'}
INCLUDED = {'success', 'mission_incomplete', 'deadlock', 'crashed'}
AXES = ('block', 'backend', 'drone_count', 'scenario', 'neighbor_search',
        'controller', 'formation_spacing', 'telemetry')
IDENTITY = ('run_id', 'seed', 'backend', 'drone_count', 'scenario', 'neighbor_search')
PATH_FIELDS = ('metrics_path', 'manifest_path', 'stdout_path', 'stderr_path')
COVERAGE = ('s6_exact_samples', 's6_nonexact_samples', 's6_exact_fraction',
            's1_steps_gated', 's1_step_count')
RUN_FIELDS = ('source_index', 'run_id', 'seed') + AXES + OUTCOMES + COVERAGE + (
    's2a_pass', 's3_pass', 's6_pass', 'status')
CELL_FIELDS = AXES + ('outcome', 'n_attempted', 'n_included', 'n_skipped',
    'n_values', 'mean', 'stddev', 'ci95_t_low', 'ci95_t_high', 'wilson_low',
    'wilson_high') + COVERAGE + ('status',)
CONTRAST_FIELDS = AXES + ('configuration', 'reference_controller', 'outcome',
    'n_attempted', 'n_included', 'reference_n_attempted', 'reference_n_included',
    'n_values', 'reference_n_values', 'n_paired', 'paired_difference',
    'welch_difference', 'welch_ci_low', 'welch_ci_high', 'welch_p',
    'mannwhitney_u', 'mannwhitney_p', 'mannwhitney_method', 'test_disagreement',
    'newcombe_difference', 'newcombe_low', 'newcombe_high', 'newcombe_p',
    'primary_p', 'family', 'holm_rank', 'holm_threshold', 'holm_significant', 'status')
EXCLUDED_FIELDS = ('source_index', 'run_id', 'seed') + AXES + (
    'status', 'process_exit_code', 'reason', 'stderr_path')
OUTPUTS = ('run-outcomes.csv', 'cell-summary.csv', 'contrasts.csv', 'excluded-runs.csv')
# Amendment A3 removed N = 5,000; A6 stopped the ablation and density blocks at
# N = 2,000, because the cost of the largest cell is a host-side O(N^3)
# formation assignment rather than the controller under test.
CAMPAIGN_N = (100, 500, 1000, 2000)
# Amendment A2 moved the pinned density level off the APF engagement boundary.
DENSE_SPACING = '10.8'


def _finite_sample(values, minimum=1):
    values = list(values)
    if len(values) < minimum or any(not math.isfinite(x) for x in values):
        raise ValueError('insufficient or non-finite statistical sample')
    return values


def _binomial(k, n):
    if not isinstance(k, int) or not isinstance(n, int) or n < 1 or not 0 <= k <= n:
        raise ValueError('binomial counts require integers with 0 <= k <= n and n > 0')


def _wilson(k, n, z):
    _binomial(k, n)
    p = float(Fraction(k, n))
    denominator = 1 + z*z/n
    centre = (p + z*z/(2*n)) / denominator
    half = z * math.sqrt(p*(1-p)/n + z*z/(4*n*n)) / denominator
    return (0.0 if k == 0 else max(0.0, centre-half),
            1.0 if k == n else min(1.0, centre+half))


def wilson_interval(k, n):
    """Two-sided 95% Wilson score interval, without continuity correction."""
    return _wilson(k, n, Z975)


@dataclass(frozen=True)
class WelchResult:
    difference: float
    standard_error: float
    degrees_of_freedom: float
    t_statistic: float
    ci_low: float
    ci_high: float
    p_value: float


def welch(a, b):
    """Welch's two-sided test and 95% interval for mean(a) - mean(b).

    The variance terms and difference are accumulated as Fractions. In the
    zero-variance limit the interval is a point; equal constants have p=1,
    unequal constants p=0. Fewer than two values in either arm is undefined.
    """
    a, b = _finite_sample(a, 2), _finite_sample(b, 2)
    difference = float(sum(map(Fraction, a))/len(a) - sum(map(Fraction, b))/len(b))
    va = exact_sample_variance(a) / len(a)
    vb = exact_sample_variance(b) / len(b)
    variance = va + vb
    if variance == 0:
        t = 0.0 if difference == 0 else math.copysign(math.inf, difference)
        return WelchResult(difference, 0.0, math.inf, t, difference, difference,
                           1.0 if difference == 0 else 0.0)
    se = math.sqrt(float(variance))
    df = float(variance**2 / (va**2/(len(a)-1) + vb**2/(len(b)-1)))
    t = difference/se
    p = regularised_incomplete_beta(df/2, 0.5, df/(df+t*t))
    half = student_t_quantile_975(df)*se
    return WelchResult(difference, se, df, t, difference-half, difference+half, p)


def _newcombe(k1, n1, k2, n2, z):
    l1, u1 = _wilson(k1, n1, z)
    l2, u2 = _wilson(k2, n2, z)
    p1, p2 = k1/n1, k2/n2
    difference = float(Fraction(k1, n1)-Fraction(k2, n2))
    return (max(-1.0, difference-math.hypot(p1-l1, u2-p2)),
            min(1.0, difference+math.hypot(u1-p1, p2-l2)))


def newcombe(k1, n1, k2, n2):
    """Newcombe method 10: independent Wilson intervals, no correction.

    R. G. Newcombe (1998), Statistics in Medicine 17:873-890, method 10.
    Opposing Wilson widths are combined by root sum of squares.
    """
    return _newcombe(k1, n1, k2, n2, Z975)


def newcombe_p_value(k1, n1, k2, n2):
    """Invert the same Newcombe interval for Holm's binary p-values.

    Find the confidence level at which the interval first includes zero;
    this uses the precommitted interval, not a substituted binary test.
    """
    _binomial(k1, n1)
    _binomial(k2, n2)
    if Fraction(k1, n1) == Fraction(k2, n2):
        return 1.0
    low, high = 0.0, 40.0
    for _ in range(100):
        middle = (low+high)/2
        left, right = _newcombe(k1, n1, k2, n2, middle)
        if left <= 0 <= right:
            high = middle
        else:
            low = middle
    return math.erfc((low+high)/(2*math.sqrt(2)))


@dataclass(frozen=True)
class MannWhitneyResult:
    u: float
    p_value: float
    method: str


def mann_whitney_u(a, b):
    """U for the first sample; two-sided probability, with average tie ranks.

    Enumerate label permutations (including ties) when C(n1+n2,n1)<=100000.
    Otherwise use the tie-corrected normal approximation with a 0.5
    continuity correction toward the null mean. Report the method with p.
    """
    a, b = _finite_sample(a), _finite_sample(b)
    n1, n2 = len(a), len(b)
    ordered = sorted((value, arm) for arm, values in enumerate((a, b)) for value in values)
    ranks, rank_sum, tie_term = [], Fraction(0), 0
    start = 0
    while start < len(ordered):
        end = start+1
        while end < len(ordered) and ordered[end][0] == ordered[start][0]:
            end += 1
        rank = Fraction(start+1+end, 2)
        ranks.extend([rank]*(end-start))
        rank_sum += rank*sum(arm == 0 for _, arm in ordered[start:end])
        tie_term += (end-start)**3 - (end-start)
        start = end
    u = rank_sum - Fraction(n1*(n1+1), 2)
    centre = Fraction(n1*n2, 2)
    distance = abs(u-centre)
    count = math.comb(n1+n2, n1)
    if count <= 100000:
        # Doubled ranks are integers; avoid rounding at permutation boundaries.
        doubled = [int(2*r) for r in ranks]
        observed = int(2*distance)
        extreme = sum(abs(sum(chosen)-n1*(n1+1)-n1*n2) >= observed
                      for chosen in combinations(doubled, n1))
        return MannWhitneyResult(float(u), extreme/count, 'exact_permutation')
    n = n1+n2
    variance = Fraction(n1*n2, 12) * (n+1-Fraction(tie_term, n*(n-1)))
    p = 1.0 if variance == 0 else math.erfc(
        max(0.0, float(distance)-0.5)/math.sqrt(2*float(variance)))
    return MannWhitneyResult(float(u), p, 'normal_tie_corrected_continuity')


def holm_bonferroni(p_values, alpha):
    """Step-down rejections, returned in the caller's original order."""
    if not math.isfinite(alpha) or not 0 < alpha < 1:
        raise ValueError('alpha must be between zero and one')
    values = list(p_values)
    if any(not math.isfinite(p) or not 0 <= p <= 1 for p in values):
        raise ValueError('p-values must be finite probabilities')
    flags = [False]*len(values)
    for rank, index in enumerate(sorted(range(len(values)), key=lambda i: values[i])):
        if values[index] > alpha/(len(values)-rank):
            break
        flags[index] = True
    return flags


def _path_from(index, value):
    path = Path(value)
    return path if path.is_absolute() else index.parent/path


def _read_index(index):
    with open(index, encoding='utf-8', newline='') as stream:
        reader = csv.DictReader(stream)
        required = set(IDENTITY+PATH_FIELDS+('status', 'process_exit_code',
                       'controller', 'formation_spacing', 'block', 'telemetry'))
        if not required.issubset(reader.fieldnames or []):
            raise ValueError('invalid campaign index header')
        rows = list(reader)
    for row in rows:
        if None in row or any(v is None for v in row.values()):
            raise ValueError('invalid campaign index row width')
        if row['controller'] not in ('apf-full',)+ABLATIONS:
            raise ValueError('unknown controller ablation')
        if row['status'] not in INCLUDED | EXCLUDED | {'failed'}:
            raise ValueError('unknown run status: '+row['status'])
        # Failed GPU attempts can retain the requested spelling; successful
        # metadata uses the resolved backend name. They belong to one cell.
        if row['backend'] == 'gpu':
            row['backend'] = 'cuda'
    return rows


def _number(value):
    result = float(value)
    if not math.isfinite(result):
        raise ValueError('non-finite metric')
    return result


def _count(value):
    result = int(value)
    if result < 0:
        raise ValueError('negative metric count')
    return result


def _spacing_matches(index_value, manifest_value) -> bool:
    """Compare a recorded formation spacing across the float32 boundary.

    The runner records the spacing it was asked for; the binary records the
    value after a float round trip, so 10.8 comes back as 10.8000002. The two
    describe the same configuration, and comparing them as text would reject
    every spacing that is not exactly representable.
    """
    manifest_text = str(manifest_value)
    if index_value == 'automatic' or manifest_text == 'automatic':
        return manifest_text == index_value
    try:
        return math.isclose(float(index_value), float(manifest_text), rel_tol=1.0e-6)
    except (TypeError, ValueError):
        return False


def _boolean(value):
    if value not in ('0', '1', 'false', 'true'):
        raise ValueError('invalid deadlock flag')
    return value in ('1', 'true')


def _reduce_raw(index, row, manifest):
    terminal = None
    exact, samples, minimum, crashes, deadlock = 0, 0, None, 0, False
    with open(_path_from(index, row['metrics_path']), encoding='utf-8', newline='') as stream:
        reader = csv.DictReader(stream)
        raw_schema = manifest.get('raw_csv_schema')
        if reader.fieldnames != list(RAW_FIELDS_BY_SCHEMA[raw_schema]):
            raise ValueError('invalid raw metrics header')
        for sample in reader:
            if None in sample or any(v is None for v in sample.values()):
                raise ValueError('invalid raw metrics row width')
            if sample['schema_version'] != raw_schema or any(
                    sample[key] != row[key] for key in IDENTITY):
                raise ValueError('raw metrics identity or schema mismatch')
            samples += 1
            deadlock |= _boolean(sample['deadlock'])
            crashes = max(crashes, _count(sample['cumulative_crashes']))
            separation_status = sample['minimum_separation_status']
            if separation_status == 'exact':
                separation = _number(sample['minimum_separation'])
                exact += 1
                minimum = separation if minimum is None else min(minimum, separation)
            elif separation_status not in ('limited', 'unavailable'):
                raise ValueError('invalid minimum separation status')
            terminal = sample
    if terminal is None:
        raise ValueError('included run has empty raw metrics')
    if manifest.get('row_count') != samples or manifest.get('dropped_count') != 0:
        raise ValueError('manifest row count or dropped count mismatch')
    if not (_number(terminal['sample_time']) == _number(terminal['state_time'])
            == _number(manifest.get('final_simulated_time'))):
        raise ValueError('manifest terminal time mismatch')
    completion_status = terminal['completion_status']
    if completion_status not in ('completed', 'unfinished', 'looping'):
        raise ValueError('invalid completion status')
    completion_time = (_number(terminal['completion_time'])
                       if completion_status == 'completed' else None)
    # S1 as amended on 2026-08-31. ScenarioRunner advances a step when its gate
    # is reached OR when its timeout expires, so completion_status alone is
    # satisfied by any run that survives to the horizon. Every step must have
    # reached its own gate for the mission to count as successful. A p2-v1 run
    # predates the field and cannot make the claim either way.
    gated = _count(terminal['scenario_steps_gated']) if 'scenario_steps_gated' in terminal else None
    step_count = _count(terminal['scenario_step_count'])
    completed = (completion_status == 'completed' and completion_time <= 220.0
                 and gated is not None and step_count > 0 and gated == step_count)
    if row['status'] == 'mission_incomplete':
        completed = False
    deadlock |= row['status'] == 'deadlock'
    if row['status'] == 'crashed' and crashes == 0:
        raise ValueError('crashed run has no recorded crashes')
    formation = _number(terminal['average_formation_error'])
    return dict(s1_completed=int(completed), s1_completion_time=completion_time,
                s1_steps_gated=gated if gated is not None else '',
                s1_step_count=step_count,
                s2a_crashes=crashes, s2b_contacts=_count(terminal['cumulative_conservative_contacts']),
                s3_formation_error=formation, s4_deadlock=int(deadlock),
                s5_mean_path_length=_number(terminal['mean_path_length']),
                s6_separation_floor=minimum, s6_exact_fraction=exact/samples,
                s6_exact_samples=exact, s6_nonexact_samples=samples-exact,
                s2a_pass=int(crashes == 0), s3_pass=int(formation <= 3.0),
                s6_pass=None if minimum is None else int(minimum >= 0.654))


def _load_runs(index, rows):
    result = []
    for row in rows:
        run = {key: row[key] for key in AXES+('run_id', 'seed', 'process_exit_code')}
        run.update({key: None for key in OUTCOMES+COVERAGE+('s2a_pass', 's3_pass', 's6_pass')})
        run.update(_index=index, source_index=index.name, status=row['status'],
                   reason=row.get('failure_reason', ''), stderr_path=row['stderr_path'])
        manifest = None
        manifest_path = _path_from(index, row['manifest_path'])
        if row['manifest_path'] and manifest_path.is_file():
            try:
                with open(manifest_path, encoding='utf-8') as stream:
                    manifest = json.load(stream)
                if not isinstance(manifest, dict):
                    raise ValueError('invalid manifest object')
            except (OSError, ValueError):
                if row['status'] not in EXCLUDED | {'failed'}:
                    raise
                # Killed processes can leave partial sidecars. Their index
                # status and reason remain reportable without a valid sidecar.
                manifest = None
        if run['status'] == 'failed':
            run['status'] = 'process_failed'
        if manifest and manifest.get('failure_reason'):
            run['reason'] = run['reason'] or manifest['failure_reason']
            if run['status'] not in ('timeout', 'skipped'):
                run['status'] = 'process_failed'
        if run['status'] in INCLUDED and row['process_exit_code'] != '0':
            run['status'] = 'process_failed'
        if run['status'] in EXCLUDED:
            reasons = {'timeout': 'wall-clock limit exceeded',
                       'process_failed': 'process or artifact validation failed (exit {})'.format(
                           row['process_exit_code']), 'skipped': 'not attempted'}
            run['reason'] = run['reason'] or reasons[run['status']]
        elif row['telemetry'] == 'off':
            # Block D intentionally has no metrics; never invent mission outcomes.
            pass
        else:
            if (not manifest or manifest.get('schema') != METADATA_SCHEMA
                    or manifest.get('raw_csv_schema') not in RAW_FIELDS_BY_SCHEMA
                    or manifest.get('run_status') != 'success'):
                raise ValueError('included run has invalid manifest')
            config = manifest.get('configuration', {})
            if (not isinstance(config, dict) or manifest.get('run_id') != row['run_id'] or any(
                    str(config.get(key, '')) != row[key]
                    for key in IDENTITY+('controller',) if key != 'run_id')
                    or not _spacing_matches(row['formation_spacing'],
                                            config.get('formation_spacing', ''))):
                raise ValueError('index and manifest identity mismatch')
            raw_path = _path_from(manifest_path, manifest.get('raw_csv_path', ''))
            if raw_path.resolve() != _path_from(index, row['metrics_path']).resolve():
                raise ValueError('manifest raw path mismatch')
            run.update(_reduce_raw(index, row, manifest))
            # All gates remain explicit even when several failures coexist.
            if run['s2a_crashes']:
                run['status'] = 'crashed'
            elif run['s4_deadlock']:
                run['status'] = 'deadlock'
            elif not run['s1_completed']:
                run['status'] = 'mission_incomplete'
        result.append(run)
    return result


def run_outcomes(index_path):
    """Return included per-run reductions; excluded rows are emitted by the writer."""
    index = Path(index_path)
    return [r for r in _load_runs(index, _read_index(index)) if r['status'] in INCLUDED]


def _included(runs):
    return [r for r in runs if r['status'] in INCLUDED]


def _coverage(runs):
    exact = sum(r['s6_exact_samples'] or 0 for r in runs)
    nonexact = sum(r['s6_nonexact_samples'] or 0 for r in runs)
    fraction = Fraction(exact, exact+nonexact) if exact+nonexact else Fraction(0)
    return dict(s6_exact_samples=exact, s6_nonexact_samples=nonexact,
                s6_exact_fraction=float(fraction)), fraction >= EXACT_FRACTION_FLOOR


def _values(runs, outcome):
    if outcome == 's6_separation_floor' and not _coverage(runs)[1]:
        return []
    return [r[outcome] for r in runs if r[outcome] is not None]


def _counts(runs):
    return dict(n_attempted=sum(r['status'] != 'skipped' for r in runs),
                n_included=len(_included(runs)),
                n_skipped=sum(r['status'] == 'skipped' for r in runs))


def _cell_summaries(groups):
    result = []
    for key, runs in sorted(groups.items()):
        included = _included(runs)
        coverage, assessable = _coverage(included)
        for outcome in OUTCOMES:
            row = dict(zip(AXES, key))
            row.update(outcome=outcome, **_counts(runs), **coverage)
            values = _values(included, outcome)
            row.update(n_values=len(values), status='success' if values else 'unavailable')
            if outcome == 's6_separation_floor' and not assessable:
                row['status'] = 'separation_not_assessable'
            if values:
                mean = exact_mean(values)
                row['mean'] = mean
                if outcome in BINARY:
                    row['wilson_low'], row['wilson_high'] = wilson_interval(sum(values), len(values))
                elif len(values) >= 2:
                    row['stddev'] = sample_stdev(values)
                    half = student_t_half_width(values)
                    row.update(ci95_t_low=mean-half, ci95_t_high=mean+half)
                else:
                    row.update(stddev='unavailable', ci95_t_low='unavailable', ci95_t_high='unavailable')
            result.append(row)
    return result


def _contrast(a, b, outcome, base):
    row = dict(base, outcome=outcome, reference_controller='apf-full')
    ac, bc = _counts(a), _counts(b)
    for field in ('n_attempted', 'n_included'):
        row[field], row['reference_'+field] = ac[field], bc[field]
    included_a, included_b = _included(a), _included(b)
    av, bv = _values(included_a, outcome), _values(included_b, outcome)
    row.update(n_values=len(av), reference_n_values=len(bv), n_paired=0, status='unavailable')
    if a and b and ({(r['drone_count'], r['seed']) for r in a}
                    != {(r['drone_count'], r['seed']) for r in b}):
        row['status'] = 'unmatched_seed_sets'
        return row
    if not av or not bv:
        if outcome == 's6_separation_floor':
            row['status'] = 'separation_not_assessable'
        return row
    # N remains in the pairing key when configurations pool several N levels.
    amap = {(r['drone_count'], r['seed']): r[outcome] for r in included_a if r[outcome] is not None}
    bmap = {(r['drone_count'], r['seed']): r[outcome] for r in included_b if r[outcome] is not None}
    pairs = sorted(amap.keys() & bmap.keys())
    row['n_paired'] = len(pairs)
    if pairs:
        row['paired_difference'] = exact_mean([Fraction(amap[k])-Fraction(bmap[k]) for k in pairs])
    mw = mann_whitney_u(av, bv)
    row.update(mannwhitney_u=mw.u, mannwhitney_p=mw.p_value, mannwhitney_method=mw.method)
    if len(av) >= 2 and len(bv) >= 2:
        w = welch(av, bv)
        row.update(welch_difference=w.difference, welch_ci_low=w.ci_low,
                   welch_ci_high=w.ci_high, welch_p=w.p_value,
                   test_disagreement=int((w.p_value <= .05) != (mw.p_value <= .05)))
        if outcome not in BINARY:
            row.update(primary_p=w.p_value, status='success')
    if outcome in BINARY:
        k1, k2 = sum(av), sum(bv)
        low, high = newcombe(k1, len(av), k2, len(bv))
        p = newcombe_p_value(k1, len(av), k2, len(bv))
        row.update(newcombe_difference=float(Fraction(k1, len(av))-Fraction(k2, len(bv))),
                   newcombe_low=low, newcombe_high=high, newcombe_p=p,
                   primary_p=p, status='success')
    return row


def _contrasts(groups, runs):
    results = []
    controller_axis = AXES.index('controller')
    for key, a in sorted(groups.items()):
        if key[controller_axis] not in ABLATIONS:
            continue
        reference = list(key)
        reference[controller_axis] = 'apf-full'
        b = groups.get(tuple(reference), [])
        for outcome in OUTCOMES:
            results.append(_contrast(a, b, outcome, dict(zip(AXES, key),
                family='exploratory', configuration='N-wise')))

    family = []
    # Fixed N sets pooled across runs, without counting time samples as repeats.
    # Patrol and its stress subset overlap by design. Missing members reserve
    # their place in Holm with p=1; incomplete N coverage earns no inference.
    configurations = (('patrol-dense', 'patrol', CAMPAIGN_N),
                      ('survey-dense', 'survey', CAMPAIGN_N),
                      ('patrol-dense-stress', 'patrol', CAMPAIGN_N[3:]))
    for configuration, scenario, counts in configurations:
        candidates = [r for r in runs if r['block'] == 'B' and r['backend'] == 'cuda'
                      and r['neighbor_search'] == 'grid' and r['telemetry'] == 'on'
                      and r['scenario'] == scenario
                      and _spacing_matches(DENSE_SPACING, r['formation_spacing'])
                      and int(r['drone_count']) in counts and 1001 <= int(r['seed']) <= 1030]
        for controller in ABLATIONS:
            a = [r for r in candidates if r['controller'] == controller]
            b = [r for r in candidates if r['controller'] == 'apf-full']
            complete = all({int(r['drone_count']) for r in arm} == set(counts) for arm in (a, b))
            base = dict(block='B', backend='cuda', drone_count='pooled', scenario=scenario,
                        neighbor_search='grid', controller=controller,
                        formation_spacing=DENSE_SPACING,
                        telemetry='on', configuration=configuration, family='confirmatory')
            for outcome in OUTCOMES:
                if outcome not in PRIMARY:
                    # Demoted and secondary outcomes are still reported at the
                    # pooled level, with intervals and no significance claim.
                    # They stay out of `family`, which Holm sizes at exactly 36.
                    results.append(_contrast(
                        a, b, outcome, dict(base, family='exploratory')))
                    continue
                row = _contrast(a, b, outcome, base)
                support = [{(r['drone_count'], r['seed']) for r in _included(arm)
                            if r[outcome] is not None} for arm in (a, b)]
                included_all_n = all({int(n) for n, _ in arm} == set(counts) for arm in support)
                if not complete or not included_all_n:
                    row.pop('primary_p', None)
                    row['status'] = 'incomplete_configuration'
                elif row['status'] == 'success':
                    if support[0] != support[1]:
                        # Differential exclusions would change the N mixture
                        # between arms. Preserve descriptive results, but do
                        # not claim a configuration-wide effect of ablation.
                        row.pop('primary_p', None)
                        row['status'] = 'unbalanced_configuration'
                family.append(row)
    p_values = [row.get('primary_p', 1.0) for row in family]
    flags = holm_bonferroni(p_values, .05)
    for rank, index in enumerate(sorted(range(36), key=lambda i: p_values[i]), 1):
        row = family[index]
        row.update(holm_rank=rank, holm_threshold=.05/(37-rank),
                   holm_significant=int(flags[index]) if 'primary_p' in row else '')
    return results+family


def _protect_outputs(indexes, output):
    protected = []
    for index, rows in indexes:
        protected.append(index)
        for row in rows:
            protected.extend(_path_from(index, row[field]) for field in PATH_FIELDS if row[field])
    targets = [output/name for name in OUTPUTS]
    for target in targets:
        for source in protected:
            if target.resolve() == source.resolve() or (
                    target.exists() and source.exists() and os.path.samefile(target, source)):
                raise ValueError('output path aliases an input artifact')
    # Check both the spelling and resolved target, so directory links cannot
    # redirect a derived write out of the designated aggregate tree.
    for path in (output.absolute(), output.resolve())+tuple(p.resolve() for p in targets):
        if not any(p.name == 'p4-aggregate' and p.parent.name == 'evidence'
                   and p.parent.parent.name == 'docs' for p in (path,)+tuple(path.parents)):
            raise ValueError('output must be under docs/evidence/p4-aggregate/')
    for i, target in enumerate(targets):
        for other in targets[:i]:
            if target.resolve() == other.resolve() or (
                    target.exists() and other.exists() and os.path.samefile(target, other)):
                raise ValueError('output files alias one another')


def _relative(path, output):
    return Path(os.path.relpath(path.resolve(), output.resolve())).as_posix()


def _portable_row(run, output):
    row = dict(run)
    index = row.pop('_index')
    row['source_index'] = _relative(index, output)
    if row['stderr_path']:
        row['stderr_path'] = _relative(_path_from(index, row['stderr_path']), output)
    # Failure messages may themselves contain absolute artifact paths.
    row['reason'] = re.sub(r'(?<!\w)(?:[A-Za-z]:[\\/]|/)[^\s\"\']+',
                           lambda m: _relative(Path(m.group()), output), str(row['reason']))
    return row


def write_statistics(index_paths, output_dir):
    """Validate all inputs and destinations before opening any output file."""
    output = Path(output_dir)
    indexes = [(Path(path), _read_index(Path(path))) for path in index_paths]
    if not indexes:
        raise ValueError('at least one index is required')
    _protect_outputs(indexes, output)
    runs = []
    cells_and_seeds = set()
    for index, rows in indexes:
        for run in _load_runs(index, rows):
            key = tuple(run[field] for field in AXES)+ (run['seed'],)
            if key in cells_and_seeds:
                raise ValueError('duplicate run or cell/seed in campaign indexes')
            cells_and_seeds.add(key)
            runs.append(run)
    runs.sort(key=lambda r: tuple(r[f] for f in AXES)+ (r['seed'], r['run_id']))
    groups = defaultdict(list)
    for run in runs:
        groups[tuple(run[field] for field in AXES)].append(run)
    portable = [_portable_row(run, output) for run in runs]
    tables = (
        (RUN_FIELDS, [r for r in portable if r['status'] in INCLUDED]),
        (CELL_FIELDS, _cell_summaries(groups)),
        (CONTRAST_FIELDS, _contrasts(groups, runs)),
        (EXCLUDED_FIELDS, [r for r in portable if r['status'] in EXCLUDED]),
    )
    output.mkdir(parents=True, exist_ok=True)
    for name, (fields, rows) in zip(OUTPUTS, tables):
        with open(output/name, 'w', encoding='utf-8', newline='\n') as stream:
            writer = csv.DictWriter(stream, fieldnames=fields, extrasaction='ignore', lineterminator='\n')
            writer.writeheader()
            writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--index', type=Path, action='append', required=True)
    parser.add_argument('--output', type=Path, default=Path('docs/evidence/p4-aggregate'))
    arguments = parser.parse_args()
    try:
        write_statistics(arguments.index, arguments.output)
    except (ValueError, OSError) as error:
        parser.exit(2, 'p4 statistics: {}\n'.format(error))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
