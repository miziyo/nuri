"""실제 5셀 사례에서 입력이나 출력이 다른 파일을 섞어 읽는지 검사한다."""

import contextlib
import copy
import io
from pathlib import Path
import shutil
import sys
import tempfile
import tomllib
import unittest

from compare_drive5 import compare, records, validate_case
from reference_drive5 import solve_reference


class CheckEditedModule(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.history = self.root / "history.csv"
        self.reference = self.root / "reference.csv"
        shutil.copyfile(self.folder / "case.toml", self.root / "case.toml")
        shutil.copyfile(self.folder / "history.csv", self.history)
        shutil.copyfile(self.origin, self.reference)

    def results(self):
        with contextlib.redirect_stdout(io.StringIO()):
            return compare(self.root, self.reference)

    def test_common_points(self):
        rows = self.results()
        self.assertEqual(len(rows), 305)
        self.assertEqual(len({(row[0], row[1]) for row in rows}), len(rows))
        self.assertEqual(set(row[0] for row in rows), set(range(0, 601, 10)))
        self.assertTrue(all(row[2] - row[3] == row[4] for row in rows))

    def test_material_and_geometry(self):
        with (self.root / "case.toml").open("rb") as stream:
            original = tomllib.load(stream)
        validate_case(original)
        changes = [
            (("boundary", 0, "ambient"), 298.15),
            (("boundary", 0, "h"), 175),
            (("boundary", 0, "region", "center", 2), 0.0),
            (("contact", 1, "conductance"), 1),
            (("probe", 0, "point", 1), 0),
            (("part", 1, "material", "specific_heat"), 450),
            (("part", 1, "geometry", "shapes", 0, "center", 0), 0),
            (("part", 1, "source", "time_profile", "factors", 8), 0),
            (("part", 1, "name"), "C01"),
            (("time", "end_time"), 300),
        ]
        for keys, replacement in changes:
            with self.subTest(keys=keys):
                changed = copy.deepcopy(original)
                node = changed
                for key in keys[:-1]:
                    node = node[key]
                node[keys[-1]] = replacement
                with self.assertRaises(ValueError):
                    validate_case(changed)

    def test_bad_rows(self):
        original = self.history.read_text(encoding="utf-8").splitlines()
        failures = [original[:2] + original[3:], original[:2] + original[1:],
                    [original[0].replace("input_W", "cooling_W")] + original[1:],
                    original[:-1] + [original[-1] + ",0"]]
        for invalid in failures:
            with self.subTest(length=len(invalid)):
                self.history.write_text("\n".join(invalid), encoding="utf-8")
                with self.assertRaises(ValueError):
                    self.results()

    def test_changed_values(self):
        for path, column in [(self.history, "C02_heat_W"), (self.history, "C01_current_A"),
                             (self.history, "maximum_K"), (self.history, "stored_J"),
                             (self.reference, "input_J"), (self.reference, "balance_J"),
                             (self.reference, "stored_J"), (self.reference, "plate_max_K")]:
            original = path.read_text(encoding="utf-8")
            for invalid in ("nan", "inf", "-inf", "123456.0"):
                with self.subTest(field=column, number=invalid):
                    rows = original.splitlines()
                    values = rows[2].split(",")
                    values[rows[0].split(",").index(column)] = invalid
                    rows[2] = ",".join(values)
                    path.write_text("\n".join(rows), encoding="utf-8")
                    with self.assertRaises(ValueError):
                        self.results()
            path.write_text(original, encoding="utf-8")

    def test_reference_spacing(self):
        rows = self.reference.read_text(encoding="utf-8").splitlines()
        self.reference.write_text("\n".join(rows[:2] + rows[3:]), encoding="utf-8")
        with self.assertRaises(ValueError):
            self.results()

    def test_no_overwrite(self):
        saved = self.reference.read_bytes()
        with self.assertRaises(FileExistsError):
            solve_reference(self.reference, 1, 2.0)
        self.assertEqual(saved, self.reference.read_bytes())
        self.assertIn(600, records(self.reference))

    def test_arguments(self):
        for factor, dt in ((0, 1), (3, 1), (1, 0), (1, 3)):
            with self.assertRaises(ValueError):
                solve_reference(self.root / "bad.csv", factor, dt)


if __name__ == "__main__":
    CheckEditedModule.folder = Path(sys.argv[1])
    CheckEditedModule.origin = Path(sys.argv[2])
    unittest.main(argv=[sys.argv[0]])
