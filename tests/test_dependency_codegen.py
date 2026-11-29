"""Dependency declarations generated for the supported capture paths."""

import asyncio
import importlib.util
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest


@pytest.mark.parametrize(
    ("device", "enable_uvc"),
    [("jpeg", False), ("/dev/video10", False), ("csi", False), ("uvc", True)],
)
def test_dependency_codegen(monkeypatch, device, enable_uvc):
    component = Path(__file__).resolve().parents[1] / "components/esp_video_camera"
    spec = importlib.util.spec_from_file_location("camera_config", component / "__init__.py")
    camera = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(camera)

    dependencies = Mock()
    options = Mock()
    extra_files = Mock()
    monkeypatch.setattr(camera, "add_idf_component", dependencies)
    monkeypatch.setattr(camera, "add_idf_sdkconfig_option", options)
    monkeypatch.setattr(camera, "add_extra_build_file", extra_files)
    monkeypatch.setattr(camera, "setup_entity", AsyncMock())
    monkeypatch.setattr(camera, "CORE", SimpleNamespace(
        using_toolchain_esp_idf=True, relative_build_path=lambda path: path,
    ))
    monkeypatch.setattr(camera.cg, "new_Pvariable", Mock())
    monkeypatch.setattr(camera.cg, "add", Mock())
    monkeypatch.setattr(camera.cg, "add_define", Mock())
    monkeypatch.setattr(camera.cg, "register_component", AsyncMock())
    monkeypatch.setattr(camera.cg, "get_variable", AsyncMock())
    asyncio.run(camera.to_code({
        "id": "camera", "i2c_id": "bus", "device": device,
        "enable_uvc": enable_uvc, "xclk_pin": 36, "xclk_frequency": 24000000,
        "enable_xclk": False, "buffer_count": 3, "resolution": "auto",
        "jpeg_quality": 10, "max_framerate": 10, "rotation": 0,
    }))

    declarations = [call.kwargs for call in dependencies.call_args_list]
    assert declarations[0] == {
        "name": "espressif/esp_video",
        "repo": "https://github.com/espressif/esp-video-components.git",
        "ref": "79ae6117e58e0cf831c8e96820af72e877b5fb82", "path": "esp_video",
    }
    assert declarations[1:] == (
        [{"name": "espressif/usb_host_uvc", "ref": "2.6.*"}] if enable_uvc else []
    )
    options.assert_any_call("CONFIG_ESP_VIDEO_USE_CUSTOMIZED_ESP_H264_VERSION", True)
    assert not any("esp_h264" in str(call) for call in extra_files.call_args_list)
