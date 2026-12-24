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

"""RTP length validation, independent of the transport."""

import struct

import pytest

from musegadget.rtc.rtp import parse_rtp


def packet(flags, tail=b""):
    return struct.pack("!BBHII", 0x80 | flags, 111, 1, 2, 200) + tail


@pytest.mark.parametrize("data", [
    packet(0x01),  # missing CSRC
    packet(0x10),  # missing extension header
    packet(0x10, b"\x12\x34\x00"),  # truncated extension header
    packet(0x10, b"\x12\x34\x00\x01"),  # missing extension data
    packet(0x20, b"x\x00"),  # zero padding count
    packet(0x20),  # no room for the padding count
    packet(0x20, b"x\x03"),  # padding extends into the header
])
def test_malformed_rtp_lengths_raise_value_error(data):
    with pytest.raises(ValueError):
        parse_rtp(data)


def test_valid_rtp_extensions_and_padding_leave_only_payload():
    csrc = struct.pack("!I", 42)
    extension = b"\x12\x34\x00\x01ABCD"
    parsed = parse_rtp(packet(0x31, csrc + extension + b"voice\x00\x02"))
    assert (parsed.payload_type, parsed.seq, parsed.timestamp, parsed.ssrc) == (111, 1, 2, 200)
    assert parsed.payload == b"voice"
    assert parse_rtp(packet(0x20, b"\x01")).payload == b""
    assert parse_rtp(packet(0x10, b"\x12\x34\x00\x00x")).payload == b"x"
