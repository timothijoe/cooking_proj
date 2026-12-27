"""Project paths and explicit hardware opt-in for the migrated entry points."""
import os
import sys
from pathlib import Path

from cooking.assets import BASELINE, ESSENTIAL, LOCAL, OUTPUTS, PROJECT

POSE = BASELINE / 'wuji_right_v1/pose.json'
MODEL = ESSENTIAL / 'teleop/hands/wuji_hand2_beta2/body/urdf/right.urdf'
RECORDINGS = LOCAL / 'research/recordings/omi_right'
RESULTS = OUTPUTS / 'omi_right'
REPORTS = LOCAL / 'media/reports/omi_right'
SDK = PROJECT / 'vendor/essential/teleop/wuji_sdk_v2026_12_21'


def require_hardware():
    if os.environ.get('COOKING_OMI_HARDWARE') != '1':
        raise SystemExit('默认离线。设备入口未开放。')


def recording(name):
    RECORDINGS.mkdir(parents=True, exist_ok=True)
    return RECORDINGS / name


class HandSDK:
    """Defer even native library imports until a hardware call is requested."""

    def __getattr__(self, name):
        require_hardware()
        if not (SDK / 'wuji_sdk/__init__.py').is_file():
            raise RuntimeError(f'Missing hand SDK: {SDK}')
        os.environ['WUJI_TELEMETRY_DISABLE'] = '1'
        sys.path.insert(0, str(SDK))
        try:
            import wuji_sdk
        finally:
            sys.path.pop(0)
        if not Path(wuji_sdk.__file__).resolve().is_relative_to(SDK):
            raise RuntimeError('Unexpected hand SDK installation')
        return getattr(wuji_sdk, name)


w = HandSDK()
