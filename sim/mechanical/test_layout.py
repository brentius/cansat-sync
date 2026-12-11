"""GPL-3.0-only. Checks that the preliminary layout still closes when an input changes."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import layout as L  # noqa: E402


class LayoutTest(unittest.TestCase):
    def test_height_inside_rule_with_margin(self):
        _, total = L.height_stack()
        self.assertLessEqual(total, L.LIMIT_HEIGHT - 1.0)

    def test_diameter_inside_rule(self):
        self.assertLess(L.SHELL_OD, L.LIMIT_DIAMETER)

    def test_every_planned_clearance_positive(self):
        rows, _ = L.clearances()
        for r in rows:
            # battery box corner and rod boss are one printed part, joined by a web
            if r['item'].startswith('Battery box corner'):
                continue
            self.assertGreaterEqual(r['clearance'], 1.0, r['item'])

    def test_structure_inside_budget_allocation(self):
        printed, other, ap, ao = L.structure_mass(L.height_stack()[1])
        self.assertLessEqual(sum(printed.values()) + sum(other.values()), ap + ao + 1.0)

    def test_rule_load_cases_have_margin(self):
        rows, landing = L.loads()
        for r in rows:
            if r['sf'] is not None:
                self.assertGreaterEqual(r['sf'], 4.0, r['case'])
        self.assertGreaterEqual(landing[1]['floor_sf'], 2.0)   # 25 mm stopping distance

    def test_stack_sums(self):
        rows, total = L.height_stack()
        self.assertAlmostEqual(rows[-1]['z_top'], total, places=2)


if __name__ == '__main__':
    unittest.main()
