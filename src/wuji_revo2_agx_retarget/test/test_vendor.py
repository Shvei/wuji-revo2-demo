import hashlib
import json
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def test_agx_snapshot_is_unmodified_and_self_contained():
    manifest = json.loads((ROOT / "VENDOR_MANIFEST.json").read_text())
    vendor = ROOT / "wuji_revo2_agx_retarget/_vendor/agx_retargeting"
    assert len(manifest["commit"]) == 40
    for relative, digest in manifest["files"].items():
        assert hashlib.sha256((vendor / relative).read_bytes()).hexdigest() == digest, relative
    assert (vendor / "description/urdf/revo2/revo2_left_hand.urdf").is_file()
    assert (vendor / "description/urdf/revo2/revo2_right_hand.urdf").is_file()
    assert "siyiovo" in (vendor / "LICENSE").read_text()
    assert "aalicecc" in (vendor / "description/urdf/revo2/LICENSE").read_text()
