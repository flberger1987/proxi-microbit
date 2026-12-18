"""Offline estimate of a page-local update. No device I/O or OTA commands.

Pass two flat binary images linked for the SAME slot. COPY can reference any
span within the previous contents of the current flash page. The decoder
verifies the reconstructed target one page at a time before counting bytes.
"""
import argparse
import hashlib
from pathlib import Path
import struct
import zlib

PAGE = 4096
MAX_IMAGE = 61 * PAGE
PAYLOAD = 224
MIN_COPY = 16
COPY = 0x8000
# Per-page SHA-256 of original bytes, CRC32 of target and two 16-bit fields.
HEADER = struct.Struct("<32sIHH")


def encode_page(old, goal):
    lookup = {}
    for i in range(len(old) - MIN_COPY + 1):
        lookup.setdefault(old[i:i+MIN_COPY], []).append(i)
    stream = bytearray()

    def literal(start, end):
        if start < end:
            stream.extend(struct.pack("<H", end - start) + goal[start:end])

    first = j = 0
    while j < len(goal):
        best = offset = 0
        for pos in lookup.get(goal[j:j+MIN_COPY], ()):
            n = MIN_COPY
            while j+n < len(goal) and pos+n < len(old) and goal[j+n] == old[pos+n]:
                n += 1
            if n > best:
                best, offset = n, pos
            if j+best == len(goal):
                break
        if best < MIN_COPY:
            j += 1
            continue
        literal(first, j)
        stream.extend(struct.pack("<HH", COPY | best, offset))
        first = j = j + best
    literal(first, j)
    return stream


def decode_page(old, stream):
    pos = 0
    data = bytearray()
    while pos < len(stream):
        tag = struct.unpack_from("<H", stream, pos)[0]
        pos += 2
        n = tag & ~COPY
        if not n or len(data)+n > PAGE:
            raise ValueError("Invalid run length")
        if tag & COPY:
            offset = struct.unpack_from("<H", stream, pos)[0]
            pos += 2
            if offset+n > len(old):
                raise ValueError("Invalid page reference")
            data.extend(old[offset:offset+n])
        else:
            if pos+n > len(stream):
                raise ValueError("Truncated literal")
            data.extend(stream[pos:pos+n])
            pos += n
    return bytes(data)


def slot(data):
    if not 8 <= len(data) <= MAX_IMAGE:
        raise ValueError("Expected a flat slot image")
    pc = struct.unpack_from("<I", data, 4)[0]
    for base in (0x2000, 0x3F000):
        if pc & 1 and base+8 <= pc < base+len(data):
            return base
    raise ValueError("Invalid reset vector")


def compare(old, new):
    if slot(old) != slot(new):
        raise ValueError("Compare the same slot across builds")
    base = old.ljust(MAX_IMAGE, b"\xff")
    next_image = new.ljust(MAX_IMAGE, b"\xff")
    equal = sum(a == b for a,b in zip(base[:len(new)], new))
    print(f"Same byte at same address: {equal}/{len(new)} ({equal/len(new):.2%})")
    for n in (224, 256, 512, PAGE):
        fixed = moved = count = 0
        for i in range(0, len(new), n):
            block = next_image[i:i+n]
            current = base[i:i+n]
            count += 1
            if hashlib.sha256(block).digest() == hashlib.sha256(current).digest():
                if block != current:
                    raise ValueError("Digest mismatch with byte check")
                fixed += 1
            elif block in base:
                moved += 1
        print(f"{n} B: {fixed}/{count} identical, {moved} found elsewhere")
    erases = modeled = packets = 0
    for i in range(0, len(new), PAGE):
        prev = base[i:i+PAGE]
        target = new[i:i+PAGE]
        full = next_image[i:i+PAGE]
        if prev == full:
            continue
        erases += int(any((b & ~a) != 0 for a,b in zip(prev, full)))
        encoded = encode_page(prev, target)
        header = HEADER.pack(hashlib.sha256(prev).digest(), zlib.crc32(target),
                             i // PAGE, len(encoded))
        rebuilt = decode_page(prev, encoded)
        if rebuilt != target:
            raise ValueError("Failed to reconstruct target")
        # A literal page can fall back to the full-image transport.
        size = min(len(header)+len(encoded), len(target))
        modeled += size
        packets += (size+PAYLOAD-1)//PAYLOAD
    print(f"Pages requiring a 0-to-1 transition: {erases}")
    print(f"Page-local model: {modeled}/{len(new)} bytes, {packets} packets. "
          f"Estimated payload reduction {1-modeled/len(new):.2%}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("old", type=Path)
    parser.add_argument("new", type=Path)
    args = parser.parse_args()
    compare(args.old.read_bytes(), args.new.read_bytes())
