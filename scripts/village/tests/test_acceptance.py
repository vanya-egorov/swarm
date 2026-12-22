"""Require complete routes and landing evidence before accepting physical runs."""

import json
import base64
from pathlib import Path
import tempfile
import time
import unittest

from scripts.village.profiles import terrain_survey_profile
from scripts.village.acceptance import validate_agents, validate_physics, validate_recovery


class AcceptanceEvidenceTest(unittest.TestCase):
    def test_terrain_profile_preserves_launches_and_stays_within_area(self):
        mission = {"Area": {"Min": {"NorthM": 0, "EastM": -50},
                            "Max": {"NorthM": 100, "EastM": 50}},
                   "Launches": [{"Position": {"NorthM": (i+0.5)*100/3, "EastM": 0}} for i in range(3)],
                   "Coverage": {}}
        terrain_survey_profile(mission)
        self.assertAlmostEqual(mission["Area"]["Max"]["EastM"] - mission["Area"]["Min"]["EastM"], 50)
        self.assertEqual(mission["Coverage"]["AltitudeM"], 8)
        mission["Launches"][2]["Position"]["EastM"] = 2
        with self.assertRaises(ValueError):
            terrain_survey_profile(mission)

    def test_stopped_observer_and_physical_violations_are_rejected(self):
        physics = {"samples": 1000, "airborneContacts": {str(i): 0 for i in range(1, 4)},
                   "outsideRegion": {str(i): 0 for i in range(1, 4)},
                   "maxHeightM": {str(i): 1.5 for i in range(1, 4)}, "minSeparationM": 12}
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            path = output / "physics-summary.json"
            path.write_text(json.dumps(physics))
            self.assertEqual(validate_physics(output, time.time()), physics)
            with self.assertRaisesRegex(RuntimeError, "observer stopped"):
                validate_physics(output, path.stat().st_mtime+5)
            physics["airborneContacts"]["2"] = 1
            path.write_text(json.dumps(physics))
            with self.assertRaisesRegex(RuntimeError, "criteria violated"):
                validate_physics(output, time.time())

    def write_agents(self, output, failed=None, missing_landing=None, partial=None):
        if failed:
            (output / "fault.json").write_text(json.dumps({"leader": failed, "term": 1}))
        for i in range(1, 4):
            records = [{"msg": "coverage agent started", "waypoints": 6}]
            if failed and i != failed:
                records.append({"msg": "coordination leader changed", "leaderId": 2, "term": 2})
            count = 1 if i in (failed, partial) else 6
            records.extend({"msg": "waypoint reached", "index": j} for j in range(1, count+1))
            if i != missing_landing:
                records.append({"msg": "landed"})
            if failed and i != failed:
                records.append({"msg": "stopped", "error": "coverage incomplete: unavailable vehicles [1]"})
            (output / f"agent-{i}.log").write_text("\n".join(json.dumps(r) for r in records))

    def test_all_routes_and_landings_are_required(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            self.write_agents(output)
            self.assertIsNone(validate_agents(output, None))
            self.write_agents(output, partial=2)
            with self.assertRaisesRegex(RuntimeError, "planned waypoints"):
                validate_agents(output, None)
            self.write_agents(output, missing_landing=3)
            with self.assertRaisesRegex(RuntimeError, "confirm landing"):
                validate_agents(output, None)

    def test_failover_requires_a_new_term_and_survivor_routes(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            self.write_agents(output, failed=1)
            self.assertEqual(validate_agents(output, 1), 2)
            path = output / "agent-3.log"
            path.write_text(path.read_text().replace('"term": 2', '"term": 1'))
            with self.assertRaisesRegex(RuntimeError, "replacement leader"):
                validate_agents(output, 1)

    def test_recovery_requires_two_contributions_and_landing_order(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            mission = {"Area": {"Min": {"NorthM": 0, "EastM": 0}, "Max": {"NorthM": 6, "EastM": 3}},
                       "Coverage": {"Direction": 1},
                       "Launches": [{"SystemID": i, "Position": {"NorthM": 2*i-1, "EastM": 1.5}} for i in (1, 2, 3)]}
            (output / "mission.json").write_text(json.dumps(mission))
            def bitmap(cells):
                bits = bytearray(3)
                for cell in cells:
                    bits[cell // 8] |= 1 << (cell % 8)
                return base64.b64encode(bits).decode()
            plan = {"ID": "same-plan", "FailedID": 2, "LandedConfirmed": True, "FailedCoverage": bitmap([6, 9]),
                    "Tasks": [{"SystemID": i, "Waypoints": [{}]} for i in (1, 3)]}
            by_vehicle = {"1": {"Bits": bitmap([*range(6), 7, 10])}, "2": {"Bits": bitmap([6, 9])},
                          "3": {"Bits": bitmap([*range(12, 18), 8, 11])}}
            paths = {}
            for i in (1, 2, 3):
                records = [{"msg": "landed", "time": "2026-11-20T12:00:00Z"}]
                if i == 2:
                    records.append({"msg": "coverage landing confirmed", "time": "2026-11-20T12:00:00Z"})
                else:
                    path = output / f"report-{i}.json"
                    paths[i] = path
                    report = {"Complete": True, "Recovery": plan, "ByVehicle": by_vehicle,
                              "BeforeRecovery": {"Bits": bitmap([*range(6), 6, 9, *range(12, 18)])},
                              "Summary": {"CoveredCells": 18, "TotalCells": 18, "MissingCells": [], "Width": 3, "CellSizeM": 1}}
                    path.write_text(json.dumps(report))
                    records.extend([{"msg": "coverage agent started", "waypoints": 2},
                                    {"msg": "waypoint reached", "index": 1}, {"msg": "waypoint reached", "index": 2},
                                    {"msg": "coverage summary", "report": str(path)},
                                    {"msg": "coverage recovery agreed", "planId": "same-plan", "time": "2026-11-20T12:00:01Z"},
                                    {"msg": "coverage recovery waypoint reached", "planId": "same-plan", "index": 1,
                                     "time": "2026-11-20T12:00:02Z"}])
                (output / f"agent-{i}.log").write_text("\n".join(json.dumps(r) for r in records))
            self.assertEqual([r["addedCells"] for r in validate_recovery(output, 2)], [2, 2])
            path = output / "agent-3.log"
            original = path.read_text()
            path.write_text(original.replace("12:00:01Z", "11:59:59Z"))
            with self.assertRaisesRegex(RuntimeError, "after landing"):
                validate_recovery(output, 2)
            path.write_text(original)
            report = json.loads(paths[3].read_text())
            report["ByVehicle"]["3"]["Bits"] = bitmap(range(12, 18))
            paths[3].write_text(json.dumps(report))
            with self.assertRaisesRegex(RuntimeError, "added no coverage"):
                validate_recovery(output, 2)


if __name__ == "__main__":
    unittest.main()
