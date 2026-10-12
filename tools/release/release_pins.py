"""Reviewed SHA256 pins, deployer/engine paths and release-wide constants."""

from __future__ import annotations

import re
from datetime import timedelta


APPROVED_MIGRATION_COMMIT = "0da4b072d5a98b4a03a8f68528c6bd3863cfd8a7"
APPROVED_MIGRATION_DEPLOYER_SHA256 = "09abbb240d6fd93d0f255e38b6dd98a6d91fc8ccd63e33ff681230d6e13f0cf4"
LYRA_HOST = "Lyra"
LYRA_TARGET = "chenliangyu@100.99.30.38"
MIGRATION_DEPLOYER = "deploy/installers/migrate-legacy-tft.sh"
TFT_OPERATION_LOCK = "/run/lock/pan-tilt-gimbal-tft-operation.lock"
TAILNET_PANEL_DEPLOYER = "deploy/installers/deploy-gimbal-tailnet-panel.sh"
APPROVED_TAILNET_PANEL_DEPLOYER_SHA256 = "0183189412f7af6dca422e032f64df24bf07a5b1d947d4877c0b2e00a9168f09"
FAN_CONTROL_DEPLOYER = "deploy/installers/deploy-gimbal-fan-api.sh"
FAN_CONTROL_ENGINE = "tools/release/deploy_fan_api.py"
APPROVED_FAN_CONTROL_DEPLOYER_SHA256 = "8aa261e1833fbde5da17dd22fe54e2a3527a0ec67ce73f3b4737e319d9a21f47"
APPROVED_FAN_CONTROL_ENGINE_SHA256 = "625f86817214bcb0a8eae7cd1d2638431bacb4b4b5f1bfa9dfcb808a93731cac"
APPROVED_TFT_STATUS_DEPLOYER_SHA256 = "bb9cf47d8b9728fda65d2c34531dadde4e5a649615a31b72d8806b016ab2d3fc"
IMU_OBSERVER_DEPLOYER = "deploy/installers/deploy-gimbal-imu-observer-release.sh"
APPROVED_IMU_OBSERVER_DEPLOYER_SHA256 = "d482eb7017396bf4df1d629b4cccbf1aeddcf5b68f92fc178d83d88169d88dd5"
CAMERA_STREAM_DEPLOYER = "deploy/installers/deploy-gimbal-camera-stream-release.sh"
APPROVED_CAMERA_STREAM_DEPLOYER_SHA256 = "f7aeafde82b0cd14ab3b80eaf6a76529b624f82545365b3c24dcd07132bfa6e8"
CAMERA_STREAM_ENGINE = "tools/release/deploy_camera_stream.py"
APPROVED_CAMERA_STREAM_ENGINE_SHA256 = "5f4ee03c34dfa4aac946d7aabb3acafc88bf9dcce49d858b1b3ba6eaa702bf26"
HOST_JOURNAL_DEPLOYER = "deploy/installers/deploy-gimbal-host-journal-release.sh"
APPROVED_HOST_JOURNAL_DEPLOYER_SHA256 = "cf81e06e872eab89241b67702cbbaaf400c78131958a79e77325bfe19a621bd6"
HOST_JOURNAL_ENGINE = "tools/release/deploy_host_journal.py"
APPROVED_HOST_JOURNAL_ENGINE_SHA256 = "de3db8cf950aef1936c8a678efc10817330e6eb31bdab14b32cccab3a28b543f"
CONTROL_RUNTIME_DEPLOYER = "deploy/installers/deploy-gimbal-control-runtime-release.sh"
APPROVED_CONTROL_RUNTIME_DEPLOYER_SHA256 = "b5b537d5b3aabde5f15ae0c15a74f8dd38ab96d33c8977c5c6c713f4db5a3a19"
CONTROL_RUNTIME_ENGINE = "tools/release/deploy_control_runtime.py"
APPROVED_CONTROL_RUNTIME_ENGINE_SHA256 = "ff23c38a642b9246ee956711722a7aadab66fe64e73aec5c95f3473b34a1a5fb"
FAILED_APPLY_OMITTED_CONTROL_ARTIFACT = "src/gimbalctl/phase1_study_tref_search.py"
FAILED_APPLY_MANIFEST_SHA256 = "9bfdbbc51913968a3804b7fbf1c168144994c00229edfae5d979c523704f1d48"
FAILED_APPLY_SOURCE_COMMIT = "6d29e955f03cc0c1d0e43d880aff0b43c9d90433"
TFT_STATUS_DEPLOYER = "tools/release/deploy_tft_status.py"
GENERATED_FIRMWARE_PATH = "generated/gimbal-st7789.bin"
MAX_PREFLIGHT_AGE = timedelta(minutes=5)
SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
COMMIT_RE = re.compile(r"^(?:[0-9a-f]{40}|[0-9a-f]{64})$")
