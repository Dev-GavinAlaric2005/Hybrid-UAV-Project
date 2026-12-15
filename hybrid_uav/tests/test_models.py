from src.config import PlantConfig, MissionConfig
from src.models import fc_step, hydrogen_rate_g_s, battery_step, mission_profile


def test_fc_step_limits():
    c = PlantConfig()
    p = fc_step(100, 1000, 1, c)
    assert c.fc_min <= p <= c.fc_max
    assert abs(p - 100) <= c.ramp_fc


def test_hydrogen_rate_poositive():
    c = PlantConfig()
    assert hydrogen_rate_g_s(500, c) > 0
    assert hydrogen_rate_g_s(0, c) == 0


def test_battery_discharge_reduces_soc():
    c = PlantConfig()
    assert battery_step(.8, 100, 10, c) < .8


def test_mission_profile():
    t, p = mission_profile(MissionConfig())
    assert len(t) == len(p) and len(t) > 2
    assert p.min() >= 0
