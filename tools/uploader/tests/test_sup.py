import pytest

from avr_sup import sup


def feed(parser, data):
    frames = []
    for b in data:
        frame = parser.handle_rx_byte(b)
        if frame is not None:
            frames.append(frame)
    return frames


def test_frame_layout_and_checksum():
    frame = sup.create_frame(sup.SupId.DATA, b"\x44\x55")
    assert frame == bytes(
        [sup.SOF, 0x03, 0x02, 0x44, 0x55, (0x03 + 0x02 + 0x44 + 0x55) & 0xFF, sup.EOF]
    )


def test_round_trip_including_empty_and_max_payload():
    payloads = [b"", b"Hello SUP!", bytes(range(sup.MAX_PAYLOAD_SIZE))]
    stream = b"".join(sup.create_data_frame(p) for p in payloads)
    frames = feed(sup.SupParser(), b"\x00\xff" + stream)
    assert [f.payload for f in frames] == payloads
    assert all(f.frame_id == sup.SupId.DATA for f in frames)


def test_oversized_payload_is_rejected_on_create():
    with pytest.raises(ValueError):
        sup.create_frame(sup.SupId.DATA, bytes(sup.MAX_PAYLOAD_SIZE + 1))


def test_bad_checksum_is_reported_and_parser_recovers():
    bad = bytearray(sup.create_data_frame(b"abc"))
    bad[-2] ^= 0xFF
    parser = sup.SupParser()
    assert feed(parser, bad) == []
    assert parser.get_last_error() == sup.SupParsingResult.ERROR_CHECKSUM
    assert len(feed(parser, sup.create_ack_frame(sup.SupId.DATA))) == 1


def test_size_and_eof_errors():
    parser = sup.SupParser()
    feed(parser, bytes([sup.SOF, sup.SupId.DATA, sup.MAX_PAYLOAD_SIZE + 1]))
    assert parser.get_last_error() == sup.SupParsingResult.ERROR_SIZE

    bad_eof = bytearray(sup.create_data_frame(b"x"))
    bad_eof[-1] = 0x00
    assert feed(parser, bad_eof) == []
    assert parser.get_last_error() == sup.SupParsingResult.ERROR_EOF
