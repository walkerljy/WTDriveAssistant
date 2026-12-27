import unittest

from src.flight_guide import Guide


class TestGuide(unittest.TestCase):
    def setUp(self):
        self.g = Guide(300, 500, [33, 100], True, False)
        self.row = dict(model='plane', t_s=0, dt_s=.02, segment_id=1, ias_kmh=400,
                        up_m=220, agl_m=None, vu_m_s=0, gear_pct=0, flaps_pct=0,
                        airbrake_pct=0, throttle_1_pct=100, roll_deg=0, pitch_deg=0,
                        aoa_deg=5, aileron_pct=0, elevator_pct=0, rudder_pct=0)
        self.fly()

    def fly(self, frames=25, **changes):
        for _ in range(frames):
            self.row['t_s'] += .02
            self.g.update({**self.row, **changes})

    def test_separate_configs(self):
        for group, settings in [('中速', {}), ('高速', dict(ias_kmh=520)),
                                ('低速', dict(ias_kmh=230)), ('襟翼33%', dict(flaps_pct=33)),
                                ('减速板', dict(airbrake_pct=100))]:
            self.fly(**settings)
            self.fly(rudder_pct=-40, **settings)
            self.assertNotIn((group, '方向-'), self.g.hits)
            self.fly(**settings)
            self.assertIn((group, '方向-'), self.g.hits)
        self.assertEqual(len(self.g.hits), 5)

    def test_interrupted_or_mixed(self):
        self.fly(4, aileron_pct=80)
        self.fly()
        self.fly(aileron_pct=50, elevator_pct=50)
        self.fly()
        for change in [dict(segment_id=2), dict(flaps_pct=33), dict(dt_s=.3),
                       dict(model='other'), dict(aileron_pct=None)]:
            self.fly(aileron_pct=50)
            self.fly(**change)
            self.fly()
        self.assertFalse(self.g.hits)

    def test_takeoff_without_radio_altitude(self):
        self.row['segment_id'] += 1
        self.fly(70, gear_pct=100, ias_kmh=120, up_m=33)
        self.fly(40, gear_pct=100, ias_kmh=175, up_m=52)
        self.fly(160, ias_kmh=210, up_m=85)
        self.fly(120, gear_pct=100, vu_m_s=-2, up_m=65)
        self.assertNotIn('起飞', self.g.missing())
        self.assertIn(('低速', '稳飞'), self.g.hits)
        self.assertNotIn('进近', self.g.missing())

    def test_guide_complete_air_config(self):
        self.fly(160)
        for axis in ('aileron_pct', 'elevator_pct', 'rudder_pct'):
            for value in (50, -50):
                self.fly(**{axis: value})
                self.fly()
        self.assertNotIn('中速', self.g.missing())
        self.assertEqual(len(self.g.hits), 7)

    def test_prop_requires_pitch_and_order(self):
        self.g = Guide(300, 500, [100], False, False, prop=True)
        self.fly(270, rpm_1=2700)
        self.assertFalse(self.g.hits)
        for throttle in (100, 30, 100, 60, 100, 30, 100, 60, 100):
            self.fly(260, throttle_1_pct=throttle, rpm_1=2400, prop_pitch_1_deg=28)
        self.assertFalse(self.g.missing())


if __name__ == '__main__':
    unittest.main()
