from unittest.mock import Mock

import pytest

from unilabos.devices.workstation.bioyond_studio.reaction_station import reaction_station as driver


@pytest.fixture
def station():
    instance = driver.BioyondReactionStation.__new__(driver.BioyondReactionStation)
    instance.hardware_interface = Mock(host="http://bioyond.invalid")
    instance.bioyond_config = {"workflow_mappings": {"核心": "core"}}
    instance._post_project_api = Mock()
    return instance


@pytest.mark.parametrize(("observe", "target", "delay", "expected"), [
    (1, 60, 5, {}),
    (2, 60, None, {"time2": "-1.00"}),
    (2, 60, -1, {"time2": "-1.00"}),
    (2, 60, 0, {"time2": "0.00"}),
    (2, 60, 5, {"time2": "5.00", "temperature2": "60.00"}),
    (2, -999, 1, {"time2": "1.00", "temperature2": "-999.00"}),
    (2, 999, 1, {"time2": "1.00", "temperature2": "999.00"}),
    (2, None, 0.01, {"time2": "0.01", "temperature2": "0.00"}),
])
def test_observation_parameters(observe, target, delay, expected):
    params = driver._observation_temperature_change(observe, target, delay)
    assert {p["Key"]: p["Value"] for p in params} == expected


@pytest.mark.parametrize(("target", "delay"), [(0, -1.01), (0, 1.001), (-999.01, 1), (999.01, 1)])
def test_invalid_temperature_change(target, delay):
    with pytest.raises(ValueError):
        driver._observation_temperature_change(2, target, delay)


def test_startup_cleanup_preserves_vendor_unknown_core_and_active(station, monkeypatch):
    kept = [
        {"id": "vendor", "source": "奔曜科技"},
        {"id": "unknown"},
        {"id": "core", "source": "客户"},
        {"id": "active", "source": "客户", "name": "运行中"},
    ]
    workflows = kept + [{"id": "merged", "source": "客户"}]
    station._post_project_api.side_effect = [
        {"code": 1, "data": {"items": workflows}},
        {"code": 1, "data": workflows},
        {"code": 1, "data": kept},
    ]
    station.hardware_interface.order_query.return_value = {"items": [{"status": 10, "workflowName": "运行中"}]}
    delete = Mock(return_value=Mock(status_code=200, json=lambda: {"code": 1}))
    monkeypatch.setattr(driver.requests, "delete", delete)

    result = station.clean_all_server_workflows()

    assert result["code"] == 1
    assert result["deleted"] == 1
    delete.assert_called_once_with("http://bioyond.invalid/api/data/order/workflows",
                                   params={"workFlowGuids": ["merged"]}, timeout=60)


@pytest.mark.parametrize("lookup", [
    {"code": 0},
    {"code": 1, "data": []},
    {"code": 1, "data": {}},
    {"code": 1, "data": [{"id": "target", "source": "奔曜科技"}]},
    {"code": 1, "data": [{"id": "target", "source": ""}]},
    {"code": 1, "data": [{"id": "target", "source": "客户"}, {"id": "target", "source": "奔曜科技"}]},
])
def test_orphan_cleanup_requires_confirmed_source(station, monkeypatch, lookup):
    station._post_project_api.return_value = lookup
    delete = Mock()
    monkeypatch.setattr(driver.requests, "delete", delete)

    station._delete_orphan_merged_workflow("target")

    delete.assert_not_called()


def test_beaker_form_order_survives_registry_regeneration(tmp_path):
    from pathlib import Path
    from shutil import copyfile

    import yaml
    from unilabos.registry.registry import Registry

    source = Path(__file__).resolve().parents[2] / "unilabos/registry/devices/reaction_station_bioyond.yaml"
    copy = tmp_path / source.name
    copyfile(source, copy)
    expected = [
        "assign_material_name", "volume", "titration_type", "temperature",
        "torque_variation", "time", "time2", "temperature2",
    ]

    _, complete, valid, _ = Registry()._load_single_device_file(copy, complete_registry=True)
    assert valid and "reaction_station.bioyond" in complete
    for path in (source, copy):
        config = yaml.safe_load(path.read_text(encoding="utf-8"))
        action = config["reaction_station.bioyond"]["class"]["action_value_mappings"]["liquid_feeding_beaker"]
        assert list(action["schema"]["properties"]["goal"]["properties"]) == expected
        assert list(action["goal_default"]) == expected


@pytest.mark.parametrize(("observe", "change", "expected"), [
    ("YES", {}, {"time2": "-1.00"}),
    ("NO", {"time2": 5, "temperature2": 60}, {}),
    ("YES", {"time2": 0, "temperature2": 60}, {"time2": "0.00"}),
    ("YES", {"time2": 5, "temperature2": 60}, {"time2": "5.00", "temperature2": "60.00"}),
])
def test_non_titration_vial_observation_step(station, observe, change, expected):
    action = "liquid_feeding_vials_non_titration"
    station.workflow_step_ids = {action: {"liquid": "feed", "observe": "observe"}}
    station.action_names = {action: {"liquid": "加液", "observe": "观察"}}
    station._resolve_material_id = Mock(return_value="试剂瓶")
    station.append_to_workflow_sequence = Mock()
    station.pending_task_params = []

    station.liquid_feeding_vials_non_titration("物料", "10", torque_variation=observe, **change)

    params = station.pending_task_params[0]["param_values"]
    assert {p["Key"]: p["Value"] for p in params["observe"]["观察"]} == {
        "temperature": "25.00", "time": "0", "torqueVariation": "2" if observe == "YES" else "1", **expected,
    }
    assert {p["Key"] for p in params["feed"]["加液"]} == {"volumeFormula", "assignMaterialName", "titrationType"}
