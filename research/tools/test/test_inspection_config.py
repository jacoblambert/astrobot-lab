"""Read-only inspection must not silently turn into a legacy navigation run."""

from pathlib import Path
import importlib.util
import re

import yaml
import pytest

ROOT = Path(__file__).resolve().parents[3]


def test_headless_configuration_keeps_corrected_sensor_and_gt_separation():
    env = yaml.safe_load((ROOT / "research/docker/docker-compose.selected-headless.yml").read_text())["services"]["astrobot-sim"][
        "environment"
    ]
    assert env["OMNILRS_HEADLESS"] == "true" and env["DISPLAY"] == ""
    assert env["OMNILRS_DISABLE_VIEWPORT_UPDATES"] == "true"
    assert env["OMNILRS_IMPORT_STAT_CACHE"] == "${SELECTED_IMPORT_STAT_CACHE:-true}"
    assert env["OMNILRS_SELECTED_EXPERIENCE"] == "${SELECTED_ISAAC_EXPERIENCE:-default}"
    assert env["ASTROBOT_SELECTED_LIDAR_PROFILE"] == "selected_optical_v2"
    assert env["OMNILRS_TERRAIN_NATIVE_PUBLISH"] == "true"
    for name in ("GT_TF_ENABLED", "GT_MAP_ENABLED", "CAMERA_ENABLED", "TERRAIN_SHADOW"):
        assert env["OMNILRS_" + name] == "false"
    assert "XAUTHORITY" not in env


def test_viewport_setting_is_explicit_headless_only_and_preserves_gui_default():
    path = ROOT / "OmniLRS/src/configurations/rendering_confs.py"
    spec = importlib.util.spec_from_file_location("viewport_rendering_config", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    values = yaml.safe_load((ROOT / "OmniLRS/cfg/rendering/ray_tracing.yaml").read_text())["renderer"]
    assert module.RendererConf(**values).disable_viewport_updates is False
    assert module.RendererConf(**values).path_stat_cache_enabled is True
    assert module.RendererConf(**dict(values, path_stat_cache_enabled=False)).path_stat_cache_enabled is False
    with pytest.raises(AssertionError, match="boolean"):
        module.RendererConf(**dict(values, path_stat_cache_enabled="false"))
    with pytest.raises(AssertionError, match="headless"):
        module.RendererConf(**dict(values, disable_viewport_updates=True))
    assert module.RendererConf(**dict(values, headless=True, disable_viewport_updates=True)).disable_viewport_updates
    with pytest.raises(AssertionError, match="boolean"):
        module.RendererConf(**dict(values, headless=True, disable_viewport_updates="true"))
    launcher = (ROOT / "docker/run_omnilrs.sh").read_text()
    assert "++rendering.renderer.disable_viewport_updates=${OMNILRS_DISABLE_VIEWPORT_UPDATES:-false}" in launcher
    assert "++rendering.renderer.path_stat_cache_enabled=${OMNILRS_IMPORT_STAT_CACHE:-true}" in launcher
    assert (
        "self.world.step(render=True)"
        in (ROOT / "OmniLRS/src/environments_wrappers/ros2/simulation_manager_ros2.py").read_text()
    )


def test_bridge_is_loopback_read_only_and_bounded():
    overlay = yaml.safe_load((ROOT / "research/docker/docker-compose.inspect.yml").read_text())
    bridge = overlay["services"]["inspection-bridge"]
    assert bridge["ports"] == ["127.0.0.1:8766:8766"]
    assert "depends_on" not in bridge
    assert bridge["restart"] == "no"
    params = yaml.safe_load((ROOT / "research/docker/foxglove_inspection.yaml").read_text())["/**"]["ros__parameters"]
    assert params["capabilities"] == ["connectionGraph"]
    assert params["num_threads"] == 2 and params["max_qos_depth"] == 2
    for key in ("client_topic_whitelist", "service_whitelist", "param_whitelist", "asset_uri_allowlist"):
        assert params[key] == ["a^"]


def test_current_topics_exposed_without_legacy_substitution():
    params = yaml.safe_load((ROOT / "research/docker/foxglove_inspection.yaml").read_text())["/**"]["ros__parameters"]
    for topic in (
        "/tf",
        "/tf_static",
        "/clock",
        "/astrobot_0/lidar_selected/points",
        "/astrobot_0/slam_raw/revisions",
        "/astrobot_0/slam_raw/aligned_points_corrected",
        "/astrobot_0/slam/aligned_points_corrected",
        "/gt/base_link_pose",
        "/astrobot_0/imu_physics/clock",
        "/terrain_shadow/request",
        "/terrain_shadow/grant",
    ):
        assert any(re.fullmatch(pattern, topic) for pattern in params["topic_whitelist"])
    assert not any(re.fullmatch(pattern, "/astrobot_0/slam/bev_costmap") for pattern in params["topic_whitelist"])


def test_gui_keeps_selected_protocol_and_gt_separation():
    env = yaml.safe_load((ROOT / "research/docker/docker-compose.inspect.yml").read_text())["services"]["astrobot-sim"]["environment"]
    for name in ("HEADLESS", "GT_TF_ENABLED", "GT_MAP_ENABLED", "TERRAIN_SHADOW"):
        assert env["OMNILRS_" + name] == "false"
    assert env["OMNILRS_TERRAIN_NATIVE_PUBLISH"] == "${INSPECT_TERRAIN_V2:-false}"
    assert env["ASTROBOT_SELECTED_LIDAR_PROFILE"] == "${ASTROBOT_SELECTED_LIDAR_PROFILE:-selected_generic_v1}"
    for name in ("NATURAL_HOLDOUT", "SELECTED_LIDAR", "PHYSICS_IMU", "ROCKS_ENABLED"):
        assert env["OMNILRS_" + name] == "true"
    assert env["OMNILRS_ENVIRONMENT_SEED"] == "43"
    assert env["OMNILRS_NATURAL_MOTION"] == "${INSPECT_ROUTE:-loop16}"
    assert env["XAUTHORITY"] == "/run/inspection.xauthority"


@pytest.mark.parametrize("authorized", [False, True])
def test_container_x11_probe_requires_authorization_and_closes_connection(authorized):
    spec = importlib.util.spec_from_file_location("check_x11", ROOT / "docker/check_x11.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    class Function:
        def __init__(self, value):
            self.value, self.calls = value, []

        def __call__(self, argument):
            self.calls.append(argument)
            return self.value

    class Library:
        XOpenDisplay = Function(123 if authorized else None)
        XCloseDisplay = Function(0)

    if authorized:
        assert module.probe_x11(lambda _: Library)["container_x11_authorized"]
        assert Library.XCloseDisplay.calls == [123]
    else:
        with pytest.raises(RuntimeError, match="Cannot open DISPLAY"):
            module.probe_x11(lambda _: Library)
        assert not Library.XCloseDisplay.calls
