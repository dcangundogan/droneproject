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
