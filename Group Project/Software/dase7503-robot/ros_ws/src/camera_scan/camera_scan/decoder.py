from pathlib import Path

import cv2


DEFAULT_MODEL_DIR = Path(__file__).with_name('models')
MODEL_FILES = ('detect.prototxt', 'detect.caffemodel', 'sr.prototxt', 'sr.caffemodel')


class QrDecoder:
    """Offline WeChat decoder with one rate-limited alternate image scale."""
    backend = 'wechat_qrcode'

    def __init__(self, model_dir=None):
        model_dir = Path(model_dir) if model_dir is not None else DEFAULT_MODEL_DIR
        paths = [model_dir / name for name in MODEL_FILES]
        missing = [str(path) for path in paths if not path.is_file()]
        if missing:
            raise FileNotFoundError('Missing WeChat QRCode models: ' + ', '.join(missing))
        if not hasattr(cv2, 'wechat_qrcode_WeChatQRCode'):
            raise RuntimeError('OpenCV must include the wechat_qrcode module')
        self.detector = cv2.wechat_qrcode_WeChatQRCode(*(str(path) for path in paths))
        self.empty_frames = 0
        self.last_pass = 'none'
        self.fallback_attempted = False

    def decode(self, image):
        self.fallback_attempted = False
        texts, _ = self.detector.detectAndDecode(image)
        texts = list(dict.fromkeys(text for text in texts if text))
        if texts:
            self.empty_frames = 0
            self.last_pass = 'original'
            return texts
        self.empty_frames += 1
        self.last_pass = 'none'
        # The recorded END screenshot fails at one rendered scale and succeeds
        # at 75%. Try that scale every third empty frame (about 0.6s at 5Hz).
        # There is at most one extra decode, never a growing image-search loop.
        if self.empty_frames % 3 == 0 and min(image.shape[:2]) >= 96:
            self.fallback_attempted = True
            smaller = cv2.resize(image,None,fx=.75,fy=.75,interpolation=cv2.INTER_LINEAR)
            texts, _ = self.detector.detectAndDecode(smaller)
            texts = list(dict.fromkeys(text for text in texts if text))
            if texts:
                self.empty_frames = 0
                self.last_pass = 'scale_0.75'
        return texts
