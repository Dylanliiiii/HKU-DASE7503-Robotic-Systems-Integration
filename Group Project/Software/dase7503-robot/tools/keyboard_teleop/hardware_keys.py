"""Read only the ten driving keys from macOS hardware state, never Quartz's
combined session table (which can retain synthetic key-down events).
"""
import ctypes
import sys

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


WINDOWS_KEY_CODES = {**{key: ord(key.upper()) for key in 'wsadqe'},
                     'left': 0x25, 'up': 0x26, 'right': 0x27, 'down': 0x28}


class WindowsHardwareKeys:
    def __init__(self):
        self._query = ctypes.WinDLL('user32').GetAsyncKeyState
        self._query.argtypes = (ctypes.c_int,)
        self._query.restype = ctypes.c_short

    def down_keys(self):
        return {name for name, code in WINDOWS_KEY_CODES.items() if self._query(code) & 0x8000}


def hardware_keys():
    if sys.platform == 'darwin':
        return MacHardwareKeys()
    if sys.platform == 'win32':
        return WindowsHardwareKeys()
    raise OSError('Keyboard control currently requires macOS or Windows')
