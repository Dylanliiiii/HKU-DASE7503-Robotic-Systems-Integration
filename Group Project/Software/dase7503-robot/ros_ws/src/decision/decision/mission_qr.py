"""Match the planned rack identity while discovering its full QR text on site."""
from camera_scan.parser import parse_payload


def rack_target(entry):
    code = entry.get('qr')
    letter = entry.get('rack')
    if code is not None:
        parsed = parse_payload(code) if isinstance(code, str) else None
        if parsed is None or not parsed.valid or parsed.kind != 'rack':
            raise ValueError('qr must be a complete valid rack code when supplied.')
        if letter is not None and letter != parsed.rack:
            raise ValueError('rack and qr identify different shelves.')
        return code, parsed.rack
    if not isinstance(letter, str) or letter not in ('A', 'B', 'C', 'D'):
        raise ValueError('Specify rack A/B/C/D for on-site discovery, or a full qr value.')
    return 'RACK'+letter, letter


def matches(expected, raw_text):
    if not isinstance(expected, str) or not isinstance(raw_text, str):
        return False
    parsed = parse_payload(raw_text)
    if not parsed.valid:
        return False
    if expected in ('RACKA', 'RACKB', 'RACKC', 'RACKD'):
        return parsed.kind == 'rack' and parsed.rack == expected[-1]
    return raw_text == expected
