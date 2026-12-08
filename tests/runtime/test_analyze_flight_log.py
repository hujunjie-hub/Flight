from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from analyze_flight_log import EVENT_FIELDS, STATE_FIELDS, analyze, timestamp_us


class FlightLogTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.directory = Path(temp.name)

    def logs(self, state_rows, event_rows):
        state = self.directory / "download-0.ulg"
        events = self.directory / "download-1.ulg"
        state.write_text(",".join(("boot_id_hex", "record_time_s", *STATE_FIELDS,
                                   "event_drops", "time_epoch")) + "\n" + state_rows,
                         encoding="utf-8")
        events.write_text(",".join(("boot_id_hex", "event_time_s", *EVENT_FIELDS, "time_epoch")) +
                          "\n" + event_rows, encoding="utf-8")
        return state, events

    def test_segments_transitions_and_partial_final_line(self):
        state, events = self.logs(
            "0000000000000001,1.000001,2,5,2,0,2,7,63,0,3\n"
            "0000000000000001,1.100001,2,7,0,2,3,7,31,4,3\n"
            "0000000000000001,0.01,2,8,0,3,3,7,0,4,4\n"
            "0000000000000001,0.",
            "0000000000000001,1.080001,9,4,5,12,3,4,8,11,3\n"
            "0000000000000002,0.5,1,4,0,0,1,0,0,0,3\n",
        )
        summary, timeline = analyze([events, state])
        self.assertEqual(len(summary["segments"]), 3)
        first, second, third = summary["segments"]
        self.assertEqual(first["max_state_gap_us"], 100_000)
        self.assertEqual(first["event_drops_last"], 4)
        self.assertEqual(first["highest_failsafe"], 2)
        self.assertEqual(second["time_epoch"], 4)
        self.assertEqual(third["state_rows"], 0)
        self.assertEqual(third["event_rows"], 1)
        self.assertEqual(summary["truncated_tail"], [{"path": str(state), "line": 5}])
        signal = next(row for row in timeline if row.get("field") == "failsafe" and row["previous"])
        event = next(row for row in timeline if row.get("event_id") == 9)
        self.assertEqual((signal["previous"], signal["value"]), ("NORMAL", "ACTION_REQUIRED"))
        self.assertLess(timeline.index(event), timeline.index(signal))
        self.assertEqual(event["permit_epoch"], 11)

    def test_corrupt_internal_row_is_reported(self):
        state, _ = self.logs("0000000000000001,invalid\n", "")
        with self.assertRaisesRegex(ValueError, r"download-0.ulg:2"):
            analyze([state])

    def test_timestamp_is_exact(self):
        self.assertEqual(timestamp_us("1000000.000001"), 1_000_000_000_001)
        with self.assertRaises(ValueError):
            timestamp_us("1.0000001")

    def test_new_diagnostics_retain_legacy_format_compatibility(self):
        state, _ = self.logs("", "")
        header = state.read_text(encoding="utf-8").strip()
        state.write_text(header + ",battery_energy,guidance_reason,actuator_fault_mask\n"
                         "0000000000000001,1,2,7,0,2,3,7,31,0,3,3,8,2\n",
                         encoding="utf-8")
        _, timeline = analyze([state])
        diagnostics = {row["field"]: row["value"] for row in timeline}
        self.assertEqual(diagnostics["battery_energy"], "CRITICAL")
        self.assertEqual(diagnostics["guidance_reason"], 8)
        self.assertEqual(diagnostics["actuator_fault_mask"], 2)


if __name__ == "__main__":
    unittest.main()
