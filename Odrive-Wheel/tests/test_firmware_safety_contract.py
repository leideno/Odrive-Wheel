"""Source-level checks for the FFB real-time contracts added to the firmware."""

from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
ODRIVE_ROOT = ROOT.parent / "ODrive-fw-v0.5.6" / "ODrive-fw-v0.5.6" / "Firmware"


def function_body(source, signature):
    start = source.index(signature)
    brace = source.index("{", start)
    depth = 0
    for index in range(brace, len(source)):
        if source[index] == "{":
            depth += 1
        elif source[index] == "}":
            depth -= 1
            if depth == 0:
                return source[brace + 1:index]
    raise AssertionError(f"Unclosed function body: {signature}")


class FirmwareSafetyContractTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.encoder_header = (
            ODRIVE_ROOT / "MotorControl" / "encoder.hpp"
        ).read_text(encoding="utf-8")
        cls.encoder = (
            ODRIVE_ROOT / "MotorControl" / "encoder.cpp"
        ).read_text(encoding="utf-8")
        cls.bridge_header = (ROOT / "inc" / "odrive_bridge.h").read_text(encoding="utf-8")
        cls.bridge = (ROOT / "src" / "odrive_bridge.cpp").read_text(encoding="utf-8")
        cls.effects = (ROOT / "src" / "EffectsCalculator.cpp").read_text(encoding="utf-8")
        cls.ffb_task = (ROOT / "src" / "ffb_task.cpp").read_text(encoding="utf-8")
        cls.commands = (ROOT / "src" / "cmd_table.cpp").read_text(encoding="utf-8")
        cls.makefile = (ROOT / "Makefile").read_text(encoding="utf-8")

    def test_motion_values_are_published_as_one_lock_free_snapshot(self):
        self.assertIn("std::atomic<float>::is_always_lock_free", self.encoder_header)
        self.assertIn("std::atomic<uint32_t>::is_always_lock_free", self.encoder_header)
        self.assertIn("ffb_motion_snapshot_sequence_", self.encoder_header)
        self.assertIn("if (sequence_before == sequence_after) return;", self.encoder_header)
        self.assertIn("std::memory_order_release", self.encoder_header)

        set_linear_count = function_body(self.encoder, "void Encoder::set_linear_count")
        self.assertLess(
            set_linear_count.index("cpu_enter_critical()"),
            set_linear_count.index("publish_ffb_motion_snapshot("),
        )
        self.assertLess(
            set_linear_count.index("publish_ffb_motion_snapshot("),
            set_linear_count.index("cpu_exit_critical(prim)"),
        )
        self.assertIn("publish_ffb_motion_snapshot(", self.encoder.split("bool Encoder::update()", 1)[1])
        self.assertIn(
            "get_ffb_motion_snapshot(*position_turns",
            self.bridge,
        )
        self.assertIn(
            "odrive_bridge_get_motion_snapshot(&turns, &velocity_turns_per_second)",
            self.ffb_task,
        )
        self.assertIn("odrive_bridge_get_motion_snapshot(float* position_turns", self.bridge_header)

    def test_cycle_diagnostics_use_atomic_maxima_and_are_resettable(self):
        self.assertIn("DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk", self.ffb_task)
        self.assertIn("DWT->CYCCNT - calc_start_cycles", self.ffb_task)
        self.assertIn("DWT->CYCCNT - loop_start_cycles", self.ffb_task)
        self.assertIn("s_ffb_calc_cycles_max.store(0", self.ffb_task)
        self.assertIn("s_ffb_loop_cycles_max.store(0", self.ffb_task)
        self.assertIn('{ "sys",   "ffbcycles",', self.commands)
        self.assertIn('{ "sys",   "ffbperf",', self.commands)

    def test_arm_build_uses_the_measured_performance_flags(self):
        self.assertIn("OPT ?= -O3", self.makefile)
        self.assertIn("-fno-math-errno", self.makefile)
        self.assertIn("-freciprocal-math", self.makefile)
        self.assertIn("-fsingle-precision-constant", self.makefile)
        self.assertIn('#include "utils.hpp"', self.effects)
        self.assertGreaterEqual(self.effects.count("our_arm_sin_f32("), 2)


if __name__ == "__main__":
    unittest.main()
