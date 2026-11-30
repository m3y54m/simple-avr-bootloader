from avr_sup import sup, uploader


class FakeBootloader:
    """Serial stand-in that ACKs every complete frame it receives."""

    def __init__(self, nack_after=None):
        self.parser = sup.SupParser()
        self.rx = bytearray()
        self.received = []
        self.nack_after = nack_after

    def write(self, data):
        for b in data:
            frame = self.parser.handle_rx_byte(b)
            if frame is None:
                continue
            self.received.append(frame)
            if self.nack_after is not None and len(self.received) > self.nack_after:
                self.rx += sup.create_nack_frame(frame.frame_id)
            else:
                self.rx += sup.create_ack_frame(frame.frame_id)

    def read(self, n):
        out, self.rx = bytes(self.rx[:n]), self.rx[n:]
        return out

    def flush(self):
        pass

    def close(self):
        pass


def test_upload_sends_command_size_and_chunks(monkeypatch):
    fake = FakeBootloader()
    monkeypatch.setattr(uploader, "open_serial", lambda *a, **k: fake)
    monkeypatch.setattr(uploader, "ACK_TIMEOUT", 0.05)
    firmware = bytes(range(256)) * 2  # 512 bytes -> 4 chunks of 128

    assert uploader.upload_firmware("fake", 57600, firmware)

    ids = [f.frame_id for f in fake.received]
    assert ids == [sup.SupId.CMD_FW_UPDATE] + [sup.SupId.DATA] * 5
    assert fake.received[1].payload == len(firmware).to_bytes(2, "little")
    assert b"".join(f.payload for f in fake.received[2:]) == firmware


def test_upload_fails_on_nack(monkeypatch):
    fake = FakeBootloader(nack_after=2)
    monkeypatch.setattr(uploader, "open_serial", lambda *a, **k: fake)
    monkeypatch.setattr(uploader, "ACK_TIMEOUT", 0.05)

    assert not uploader.upload_firmware("fake", 57600, bytes(300))
