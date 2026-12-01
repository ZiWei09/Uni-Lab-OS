import pytest

from unilabos.devices.workstation.bioyond_studio.reaction_station import reaction_station as driver


@pytest.mark.parametrize(("observe", "target", "delay", "expected"), [
    (1, 60, 5, {}),
    (2, 60, None, {"time2": "-1.00"}),
    (2, 60, -1, {"time2": "-1.00"}),
    (2, 60, 0, {"time2": "0.00"}),
    (2, 60, 5, {"time2": "5.00", "temperature2": "60.00"}),
    (2, None, 0.01, {"time2": "0.01", "temperature2": "0.00"}),
])
def test_observation_parameters(observe, target, delay, expected):
    params = driver._observation_temperature_change(observe, target, delay)
    assert {p["Key"]: p["Value"] for p in params} == expected


@pytest.mark.parametrize(("target", "delay"), [(0, -1.01), (0, 1.001), (-1, 1), (10000, 1)])
def test_invalid_temperature_change(target, delay):
    with pytest.raises(ValueError):
        driver._observation_temperature_change(2, target, delay)
