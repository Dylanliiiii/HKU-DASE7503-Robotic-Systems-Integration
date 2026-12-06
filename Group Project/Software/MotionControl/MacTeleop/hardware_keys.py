"""Read only the ten driving keys from macOS hardware state, never Quartz's
combined session table (which can retain synthetic key-down events).
"""
import ctypes

KEY_CODES = {'w': 0x0D, 's': 0x01, 'a': 0x00, 'd': 0x02,
             'q': 0x0C, 'e': 0x0E, 'left': 0x7B, 'right': 0x7C,
             'down': 0x7D, 'up': 0x7E}
HID_SYSTEM_STATE = 1


class MacHardwareKeys:
    def __init__(self):
        self._library = ctypes.CDLL('/System/Library/Frameworks/CoreGraphics.framework/CoreGraphics')
        self._query = self._library.CGEventSourceKeyState
        self._query.argtypes = (ctypes.c_int32, ctypes.c_uint16)
        self._query.restype = ctypes.c_bool

    def down_keys(self):
        return {name for name, code in KEY_CODES.items() if self._query(HID_SYSTEM_STATE, code)}
