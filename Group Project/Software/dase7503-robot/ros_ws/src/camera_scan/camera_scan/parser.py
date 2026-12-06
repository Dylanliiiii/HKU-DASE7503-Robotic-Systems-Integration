from dataclasses import dataclass
import re


@dataclass(frozen=True)
class ParsedQr:
    valid: bool
    kind: str
    rack: str = ''
    team_token: str = ''


def parse_payload(raw_text: str) -> ParsedQr:
    if raw_text in ('START', 'END'):
        return ParsedQr(True, raw_text.lower())
    match = re.fullmatch(r'RACK([A-D])_([A-Za-z0-9]{4})', raw_text)
    if match:
        return ParsedQr(True, 'rack', match[1], match[2])
    return ParsedQr(False, 'invalid')
