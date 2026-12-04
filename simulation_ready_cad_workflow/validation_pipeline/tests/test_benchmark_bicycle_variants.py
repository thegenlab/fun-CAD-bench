"""Static contract of real bicycle mass/external force and chain/shaft transmission branches, without loading CAD."""

import unittest
from benchmark_templates.runtime import ProtocolValues
from benchmark_templates.families import BM07

TEST_PROTOCOL = {
    "bell_effort_n": 1.0,
    "cargo_force_n": 49.05,
    "cargo_mass_kg": 1.4784,
    "cargo_mass_tol_kg": 1e-05,
    "cargo_mode": "source_payload",
    "drive_kind": "chain",
    "max_cargo_deflection_m": 0.005,
    "max_joint_separation_m": 0.004,
    "max_slip_m_s": 0.2,
    "max_tilt_rad": 0.1,
    "min_bell_impulse_ns": 0.001,
    "min_chain_engagement_m": 0.001,
    "min_distance_m": 0.1,
    "min_ground_force_n": 1.0,
    "pedal_gain": 10.0,
    "pedal_speed_rad_s": 2.0,
    "pedal_torque_nm": 20.0,
    "phase_s": 1.0,
    "ratio_tolerance": 0.05,
    "settle_s": 0.1,
    "speed_floor_rad_s": 0.1,
    "steer_gain": 16.0,
    "steer_rad": 0.25,
    "steer_tolerance_rad": 0.03,
    "steer_torque_nm": 4.0,
    "structure": "two_wheel",
    "wheel_to_pedal_ratio": 2.27027027027027,
}


class BicycleVariantTests(unittest.TestCase):
    def protocol(self, mode):
        return {
            **TEST_PROTOCOL,
            "cargo_mode": mode,
            "cargo_mass_kg": 1.4784,
            "cargo_mass_tol_kg": 0.001,
        }

    def test_payload_has_mass_check_and_no_duplicate_force(self):
        t = BM07.build(
            ProtocolValues(BM07.PARAMETERS, self.protocol("source_payload"))
        ).validate()
        loaded = next(x for x in t.trials if x.id == "loaded_ride")
        self.assertNotIn("cargo", [a.port for a in loaded.actions])
        self.assertIn("cargo.mass_kg", loaded.required_signals)
        self.assertIn("cargo_mass", [c.id for c in loaded.checks])
        self.assertEqual(
            {"BM07-F01", "BM07-F03", "BM07-F04", "BM07-F05"}, set(t.source_task_ids)
        )

    def test_default_force_has_actual_force_check(self):
        p = self.protocol("external_force")
        p.pop("cargo_mode")
        p.pop("cargo_mass_kg")
        p.pop("cargo_mass_tol_kg")
        t = BM07.build(ProtocolValues(BM07.PARAMETERS, p)).validate()
        loaded = next(x for x in t.trials if x.id == "loaded_ride")
        self.assertIn("cargo", [a.port for a in loaded.actions])
        self.assertIn("cargo.force_n", loaded.required_signals)
        self.assertIn("cargo_force", [c.id for c in loaded.checks])

    def test_shaft_branch_keeps_real_transmission_integrity_checks(self):
        p = self.protocol("source_payload")
        p.update(drive_kind="shaft", max_drive_mesh_gap_m=0.002)
        t = BM07.build(ProtocolValues(BM07.PARAMETERS, p)).validate()
        ride = next(x for x in t.trials if x.id == "ride_steer_ring")
        names = [c.id for c in ride.checks]
        self.assertNotIn("chain", names)
        self.assertIn("shaft_material_connection", names)
        self.assertIn("shaft_support", names)
        self.assertIn("drive.max_mesh_gap_m", ride.required_signals)
        self.assertIn("ratio", names)
        self.assertIn("rolling", names)


if __name__ == "__main__":
    unittest.main()
