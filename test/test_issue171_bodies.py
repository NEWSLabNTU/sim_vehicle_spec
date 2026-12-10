"""The two bodies scensim issue 171 adds beside the Model 3, for czp RL's E1: the Nissan Micra
(small, light, front-driven) and the fire truck (long, heavy, braking-limited). The user's
rulings of 2026-12-10: the ev-model fit to each car's published figures; lag assumed with a basis
(CARLA has none to measure); published braking and acceleration cited; the firetruck, not the
three-axle european_hgv."""
import math
import unittest
from pathlib import Path

from sim_vehicle_spec import spec

ROOT = Path(__file__).resolve().parent.parent
LAGS = ("brakes.dead_time", "brakes.time_constant", "powertrain.motor_time_constant")


def load(name):
    return spec.load(str(ROOT / "vehicles" / f"{name}.yaml"))


def raw(name):
    import yaml
    with open(ROOT / "vehicles" / f"{name}.yaml") as f:
        return yaml.safe_load(f)


def point_mass(d, to_v=None, top=False, factor=1.04, dt=0.001):
    """The ev envelope at the road on a point mass with the spec's resistance: the time to
    `to_v` m/s, or (top) the speed where the drive meets the resistance."""
    p, r, g = d["powertrain"], d["resistance"], d["geometry"]
    m, rad = d["inertia"]["mass"], g["wheel_radius"]
    f_max = p["motor_peak_torque"] * p["gear_ratio"] / rad
    v_cap = p["motor_max_rpm"] * 0.95 * 2 * math.pi / 60 / p["gear_ratio"] * rad

    def drive(v):
        return 0.0 if v >= v_cap else min(f_max, p["motor_peak_power"] / max(v, 0.1))

    def resist(v):
        return (r["rolling_coefficient"] * m * 9.81
                + 0.5 * r["air_density"] * r["drag_coefficient"] * r["frontal_area"] * v * v)

    if top:
        v = 0.0
        while drive(v + 0.01) > resist(v + 0.01):
            v += 0.01
        return v
    v = t = 0.0
    while v < to_v:
        v += (drive(v) - resist(v)) / (m * factor) * dt
        t += dt
        assert t < 300, "never reaches it"
    return t


class TheBodies(unittest.TestCase):
    def test_each_is_its_carla_body(self):
        for name, model in (("nissan_micra", "vehicle.nissan.micra"),
                            ("fire_truck", "vehicle.carlamotors.firetruck")):
            self.assertEqual(raw(name)["body"]["catalogue_model"], model)
            load(name)    # the spec validates

    def test_each_box_is_carlas_measured_one(self):
        # scensim's check_scenario_vehicles holds the catalog to CARLA 0.9.16's measured boxes
        # (scensim_carla_world's blueprint_boxes_0.9.16.yaml), within 2 cm: length, width,
        # height and one track. The fire truck's track is its rear one, 2.022 m (the front is
        # 2.383 m; the user's ruling, 2026-12-10, takes CARLA's), and its width is the box's,
        # not the render's over the mirrors.
        for name, dims, track in (("nissan_micra", (3.633, 1.845, 1.501), 1.401),
                                  ("fire_truck", (8.468, 2.891, 3.827), 2.022)):
            _, got = spec.box(load(name))
            for g, want in zip(got, dims):
                self.assertAlmostEqual(g, want, delta=0.02, msg=name)
            self.assertAlmostEqual(raw(name)["geometry"]["wheel_tread"], track, delta=0.02,
                                   msg=name)

    def test_neither_is_an_autoware_car(self):
        # Both are driven by czp RL's policy and name no sensors (issue 171 measures dynamics
        # only), so neither is an Autoware car: autoware_sim_vehicle refuses an Autoware car
        # without sensors.
        for name in ("nissan_micra", "fire_truck"):
            self.assertIs(raw(name).get("autoware_car"), False, name)
            self.assertFalse(spec.autoware_car(load(name)), name)

    def test_the_hgv_is_not_used(self):
        """Three axles: no spec is for it (the user's ruling, 2026-12-10)."""
        for p in (ROOT / "vehicles").glob("*.yaml"):
            self.assertNotEqual(raw(p.stem).get("body", {}).get("catalogue_model"),
                                "vehicle.carlamotors.european_hgv", p.name)

    def test_the_bodies_span_length_and_mass(self):
        """E1 needs the varying groups to differ: 3.6 m to 8.5 m, 1 t to 20 t."""
        m, f = raw("nissan_micra"), raw("fire_truck")
        length = lambda d: (d["geometry"]["wheel_base"] + d["geometry"]["front_overhang"]  # noqa: E731
                            + d["geometry"]["rear_overhang"])
        self.assertLess(length(m), 4.0)
        self.assertGreater(length(f), 8.0)
        self.assertLess(m["inertia"]["mass"], 1200)
        self.assertGreater(f["inertia"]["mass"], 15000)


class LagIsAssumed(unittest.TestCase):
    def test_every_lag_is_assumed_with_a_basis(self):
        for name in ("nissan_micra", "fire_truck"):
            prov = raw(name)["provenance"]
            for k in LAGS:
                self.assertTrue(prov[k].get("assumed"), (name, k))
                self.assertTrue(prov[k].get("basis"), (name, k))

    def test_the_air_brakes_meet_their_published_limits(self):
        """ECE R13 Annex 6 2.4: 75 % of the chamber pressure within 0.6 s; FMVSS 121
        S5.3.3.1(a): 60 psi (taken as half) within 0.45 s."""
        b = raw("fire_truck")["brakes"]
        at = lambda share: b["dead_time"] - b["time_constant"] * math.log(1 - share)  # noqa: E731
        self.assertLessEqual(at(0.75), 0.6)
        self.assertLessEqual(at(0.5), 0.45)


class TheFitMeetsThePublishedFigures(unittest.TestCase):
    def test_the_micra(self):
        """K13 1.2: 0-100 km/h in 13.7 s, 170 km/h (ADAC Autokatalog)."""
        d = raw("nissan_micra")
        self.assertAlmostEqual(point_mass(d, 100 / 3.6), 13.7, delta=0.5)
        self.assertAlmostEqual(point_mass(d, top=True) * 3.6, 170.0, delta=5.0)

    def test_the_fire_truck(self):
        """NFPA 1901: 35 mph within 25 s, and at most 68 mph over 26,000 lb GVWR."""
        d = raw("fire_truck")
        self.assertLess(point_mass(d, 35 * 0.44704), 25.0)
        self.assertLessEqual(point_mass(d, top=True), 68 * 0.44704 + 0.5)

    def test_both_cite_their_published_figures(self):
        prov = raw("nissan_micra")["provenance"]
        self.assertIn("ADAC", prov["powertrain"]["basis"])
        self.assertIn("41.0 m", prov["brakes"]["basis"])
        prov = raw("fire_truck")["provenance"]
        for cite in ("NFPA 1901", "FMVSS 121", "ECE R13"):
            self.assertIn(cite, prov["brakes"]["basis"])


if __name__ == "__main__":
    unittest.main()
