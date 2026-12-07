#!/usr/bin/env python3
"""Unit tests for tools/power_log_analyzer.py."""

import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import power_log_analyzer as pla


class PowerLogAnalyzerTest(unittest.TestCase):
    def test_wpilog_roundtrip_and_diagnostics(self):
        with tempfile.TemporaryDirectory() as tmp:
            log_path = Path(tmp) / "demo.wpilog"
            json_path = Path(tmp) / "summary.json"
            rc = pla.main(["--generate-demo-wpilog", str(log_path), "--json-out", str(json_path)])
            self.assertEqual(rc, 0)
            self.assertTrue(json_path.exists())

            summary = json.loads(json_path.read_text(encoding="utf-8"))
            self.assertAlmostEqual(summary["battery_health"]["internal_resistance_mohms"], 36.0, delta=3.0)
            self.assertAlmostEqual(summary["battery_health"]["open_circuit_voltage_v"], 12.35, delta=0.2)
            self.assertGreaterEqual(len(summary["brownout_events"]), 1)
            self.assertEqual(summary["brownout_events"][0]["event_type"], "BROWNOUT")
            self.assertEqual(summary["brownout_events"][0]["top_subsystems"][0]["subsystem"], "Drum")
            self.assertEqual(len(summary["stall_findings"]), 1)
            self.assertEqual(summary["stall_findings"][0]["motor"], "IntakeDeploy/Deploy1")
            self.assertEqual(len(summary["can_health"]), 3)

    def test_nt_prefixed_json_log_and_chatter_detection(self):
        with tempfile.TemporaryDirectory() as tmp:
            jpath = Path(tmp) / "nt_dump.json"
            series = {
                "NT:/Telemetry/Power/System/BatteryVoltage_V": [],
                "NT:/Telemetry/Power/System/EstimatedTotalCurrent_A": [],
                "NT:/Telemetry/Power/Motors/Drum/Right1/SupplyCurrent_A": [],
                "NT:/Telemetry/Power/Motors/Drum/Right1/StatorCurrent_A": [],
                "NT:/Telemetry/Power/Motors/Drum/Right1/AppliedVoltage_V": [],
                "NT:/Telemetry/Power/Motors/Drum/Right1/Velocity_RPS": [],
                "NT:/Telemetry/Drum/Target_RPS": [],
                "NT:/Telemetry/Drum/Velocity_RPS": [],
            }
            for i in range(150):
                t = i * 0.02
                series["NT:/Telemetry/Power/System/BatteryVoltage_V"].append([t, 12.2 - 0.02 * (i % 10)])
                series["NT:/Telemetry/Power/System/EstimatedTotalCurrent_A"].append([t, 12.0 + 4.0 * (i % 10)])
                series["NT:/Telemetry/Power/Motors/Drum/Right1/SupplyCurrent_A"].append([t, 20.0])
                series["NT:/Telemetry/Power/Motors/Drum/Right1/StatorCurrent_A"].append([t, 25.0])
                # Rapid voltage oscillation (+10V / +4V alternating)
                series["NT:/Telemetry/Power/Motors/Drum/Right1/AppliedVoltage_V"].append([t, 10.0 if i % 2 == 0 else 4.0])
                series["NT:/Telemetry/Power/Motors/Drum/Right1/Velocity_RPS"].append([t, 76.0])
                series["NT:/Telemetry/Drum/Target_RPS"].append([t, 80.0])
                series["NT:/Telemetry/Drum/Velocity_RPS"].append([t, 76.0])

            jpath.write_text(json.dumps(series), encoding="utf-8")
            rep = pla.analyze_series(pla.read_json_log(jpath), str(jpath))
            issues = {x["issue"] for x in rep.pid_inefficiencies}
            self.assertIn("HIGH_FREQUENCY_CONTROL_CHATTER", issues)
            self.assertIn("STEADY_STATE_VELOCITY_ERROR", issues)


if __name__ == "__main__":
    unittest.main()
