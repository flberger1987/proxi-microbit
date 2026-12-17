"""Frame Ozzy's mixed text, telemetry, thread stats and raw IR notifications."""
from ir_compare import FRAME as IR_FRAME
from mag_protocol import SIZES as MAG_SIZES
from mag_spectrum import SIZES as FFT_SIZES
from radar_protocol import SIZES as RADAR_SIZES

SIZES = {0xAB: 36, 0xAC: 12, 0xAD: IR_FRAME.size, **MAG_SIZES, **FFT_SIZES, **RADAR_SIZES}


def frames(buffer, data):
    """Respect binary lengths even when a value contains LF, CR or another magic byte."""
    buffer.extend(data)
    while buffer:
        tag = buffer[0]
        if tag in SIZES:
            length = SIZES[tag]
            if len(buffer) < length:
                return
            packet = bytes(buffer[:length])
            del buffer[:length]
            if tag == 0xAD or packet[1] == 1:
                yield tag, packet
            continue
        # NUS text is UTF-8/ASCII, newline terminated. Recover at the next binary frame.
        end = buffer.find(b"\n")
        magic = min((i for i in (buffer.find(m) for m in SIZES) if i >= 0), default=len(buffer))
        if end >= 0 and end < magic:
            text = bytes(buffer[:end]).rstrip(b"\r")
            del buffer[:end+1]
            if text:
                yield None, text
        elif magic < len(buffer):
            del buffer[:magic]
        else:
            if len(buffer) > 256:
                buffer.clear()
            return


def rate_hz(before, now):
    delta = (now - before) & 0xFFFFFFFF if before is not None else 0
    return 1000 / delta if 0 < delta < 10000 else 0.0
