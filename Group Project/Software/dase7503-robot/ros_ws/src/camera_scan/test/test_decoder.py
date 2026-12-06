import cv2
import numpy as np
import pytest
from pathlib import Path
from unittest.mock import Mock
from camera_scan.decoder import QrDecoder


@pytest.mark.parametrize('text', ['START', 'END', 'RACKA_4X6M', 'RACKB_AM9L', 'RACKC_K8Y3', 'RACKD_R983'])
@pytest.mark.parametrize('rotation', [0, 1, 2, 3])
def test_decodes_images_in_each_orientation(text, rotation):
    qr = cv2.QRCodeEncoder_create().encode(text)
    qr = cv2.copyMakeBorder(qr, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
    qr = cv2.resize(qr, None, fx=6, fy=6, interpolation=cv2.INTER_NEAREST)
    assert QrDecoder().decode(np.ascontiguousarray(np.rot90(qr, rotation))) == [text]


def test_blank_frame_has_no_detection():
    assert QrDecoder().decode(np.full((480, 640, 3), 255, dtype=np.uint8)) == []


def test_bundled_models_match_pinned_manifest():
    import hashlib
    import json
    from camera_scan.decoder import DEFAULT_MODEL_DIR, MODEL_FILES
    manifest = json.loads((DEFAULT_MODEL_DIR / 'manifest.json').read_text())
    for name in MODEL_FILES:
        assert hashlib.sha256((DEFAULT_MODEL_DIR / name).read_bytes()).hexdigest() == manifest['files'][name]['sha256']
    assert (DEFAULT_MODEL_DIR / 'LICENSE').is_file()


def test_missing_models_fail_at_startup(tmp_path):
    with pytest.raises(FileNotFoundError, match='Missing WeChat QRCode models'):
        QrDecoder(tmp_path)


def test_alternate_scale_is_bounded_and_only_runs_after_three_empty_frames():
    decoder=QrDecoder()
    detector=Mock()
    detector.detectAndDecode.side_effect=[([],None),([],None),([],None),(['END','END'],None),(['START'],None)]
    decoder.detector=detector
    image=np.full((480,640,3),255,dtype=np.uint8)
    assert decoder.decode(image)==[]
    assert decoder.decode(image)==[]
    assert detector.detectAndDecode.call_count==2
    assert decoder.decode(image)==['END']
    assert detector.detectAndDecode.call_count==4
    assert detector.detectAndDecode.call_args.args[0].shape==(360,480,3)
    assert decoder.last_pass=='scale_0.75'
    assert decoder.decode(image)==['START']
    assert not decoder.fallback_attempted and decoder.empty_frames==0


def test_rendered_end_camera_view_can_decode_within_three_attempts():
    # Operator screenshot crop, not a raw camera recording or latency benchmark.
    image=cv2.imread(str(Path(__file__).with_name('data')/'end_camera_view.png'))
    assert image is not None
    decoder=QrDecoder()
    outputs=[decoder.decode(image) for _ in range(3)]
    assert any('END' in texts for texts in outputs)
