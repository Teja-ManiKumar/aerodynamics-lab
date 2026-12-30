"""Local request fixtures only. No connection or provider data."""
from urllib.request import Request

import pytest

from physics.validation.zenodo_official_fallback import RECORD_ID, _OnlyOfficialZenodoRedirects


def test_redirect_count_follows_each_request_without_sending_internal_headers():
    policy = _OnlyOfficialZenodoRedirects()
    url = f"https://zenodo.org/api/records/{RECORD_ID}/files/fixture.csv/content"
    original = Request(url)
    for _ in range(2):
        request = original
        for hop in range(1, 4):
            target = f"{url}?step={hop}"
            request = policy.redirect_request(request, None, 302, "", {}, target)
            assert request.full_url == target
            assert all(name.lower() != "x-source-redirect-hop" for name, _ in request.header_items())
        with pytest.raises(ValueError, match="too many"):
            policy.redirect_request(request, None, 302, "", {}, url)


@pytest.mark.parametrize("url", [
    "http://zenodo.org/api/example",
    "https://example.invalid/api/example",
    "https://zenodo.org:444/api/example",
    "https://zenodo.org/other",
])
def test_redirect_destination_is_checked_before_following(url):
    request = Request("https://zenodo.org/api/example")
    with pytest.raises(ValueError, match="outside pinned"):
        _OnlyOfficialZenodoRedirects().redirect_request(request, None, 302, "", {}, url)
