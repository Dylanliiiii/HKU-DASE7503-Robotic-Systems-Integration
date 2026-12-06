import pytest
from camera_scan.parser import parse_payload


@pytest.mark.parametrize('text,kind,rack,token', [
    ('START', 'start', '', ''), ('END', 'end', '', ''),
    ('RACKA_4X6M', 'rack', 'A', '4X6M'),
    ('RACKB_AM9L', 'rack', 'B', 'AM9L'),
    ('RACKC_K8Y3', 'rack', 'C', 'K8Y3'),
    ('RACKD_R983', 'rack', 'D', 'R983'),
    ('RACKA_a1B2', 'rack', 'A', 'a1B2'),
])
def test_valid_payload(text, kind, rack, token):
    result = parse_payload(text)
    assert (result.valid, result.kind, result.rack, result.team_token) == (True, kind, rack, token)


@pytest.mark.parametrize('text', ['', 'start', ' START', 'END\n', 'RACKE_AB12',
                                      'RACKA_ABC', 'RACKA_ABCDE', 'RACKA_A!12'])
def test_invalid_payload(text):
    result = parse_payload(text)
    assert not result.valid
    assert result.kind == 'invalid'
    assert result.rack == result.team_token == ''
