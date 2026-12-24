# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Media address selection without a live DNS or ICE endpoint."""

import asyncio
import socket

import pytest

from musegadget.rtc.join import JoinAnswer, JoinOffer
from musegadget.rtc.media import MediaSession, _Path


@pytest.mark.parametrize("ipv4,ipv6,family,expected", [
    ("192.0.2.1", "", socket.AF_INET, "192.0.2.1"),
    ("", "2001:db8::1", socket.AF_INET6, "2001:db8::1"),
])
def test_advertised_media_address_is_tried_when_dns_fails(monkeypatch, ipv4, ipv6, family, expected):
    async def scenario():
        offer = JoinOffer(b"", "client", "server", "clientpwd", "serverpwd", bytes(30), "1", 1)
        answer = JoinAnswer("server", 200, ipv4, ipv6)
        session = MediaSession(offer, answer, "media.example", 3478, tcp=False)
        tried = []

        async def fail_dns(*args, **kwargs):
            raise socket.gaierror(socket.EAI_AGAIN, "temporary DNS failure")

        async def open_udp(address_family, addr):
            tried.append((address_family, addr))
            path = _Path("udp", session)
            session._paths.append(path)
            session._selected = path
            session._connected.set()

        monkeypatch.setattr(asyncio.get_running_loop(), "getaddrinfo", fail_dns)
        monkeypatch.setattr(session, "_open_udp", open_udp)
        try:
            assert await session.connect(timeout=1) == "udp"
            assert tried == [(family, (expected, 3478))]
        finally:
            await session.close()

    asyncio.run(scenario())


def test_dns_failure_without_advertised_addresses_is_not_hidden(monkeypatch):
    async def scenario():
        offer = JoinOffer(b"", "client", "server", "clientpwd", "serverpwd", bytes(30), "1", 1)
        session = MediaSession(offer, JoinAnswer("server", 200, "", ""), "media.example", 3478)

        async def fail_dns(*args, **kwargs):
            raise socket.gaierror(socket.EAI_AGAIN, "temporary DNS failure")

        monkeypatch.setattr(asyncio.get_running_loop(), "getaddrinfo", fail_dns)
        try:
            with pytest.raises(socket.gaierror):
                await session.connect(timeout=1)
        finally:
            await session.close()

    asyncio.run(scenario())
