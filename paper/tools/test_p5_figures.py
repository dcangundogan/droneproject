"""Hand-derived fixtures; all synthetic artifacts live in a temporary tree."""

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import p5_figures as figures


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


if __name__ == '__main__':
    unittest.main()
