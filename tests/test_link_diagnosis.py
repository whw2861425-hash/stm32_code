"""Prevent field diagnostics from confusing missing counters with wiring proof."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from link_diagnosis import classify_link


class LinkDiagnosisTests(unittest.TestCase):
    def test_error_storm_is_not_assigned_to_wiring(self):
        code, text = classify_link({'g_uart1_rx_bytes': 0, 'g_uart1_rx_errors': 2304})
        self.assertEqual(code, 'RX_RECOVERY_ERROR')
        self.assertIn('wiring is not established', text)

    def test_silent_zero_counters_remain_undetermined(self):
        code, _ = classify_link({'g_uart1_rx_bytes': 0, 'g_uart1_rx_errors': 0})
        self.assertEqual(code, 'RX_UNDETERMINED')

    def test_counted_bytes_without_frames(self):
        code, _ = classify_link({'g_uart1_rx_bytes': 200, 'parser_frames': 0})
        self.assertEqual(code, 'PROTOCOL_INCOMPLETE')

    def test_parsed_rejected_commands(self):
        code, _ = classify_link({'g_uart1_rx_bytes': 200, 'parser_frames': 12,
                                 'g_rpi_accepted': 0})
        self.assertEqual(code, 'COMMAND_REJECTED')

    def test_acceptance_does_not_prove_return_path(self):
        code, text = classify_link({'g_uart1_rx_bytes': 2448, 'parser_frames': 154,
                                    'g_rpi_accepted': 153})
        self.assertEqual(code, 'MCU_RX_ACCEPTED')
        self.assertIn('does not prove TX delivery or PC reception', text)


if __name__ == '__main__':
    unittest.main(verbosity=2)
