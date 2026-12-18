"""Decode BOOT? first-event timestamps in ms relative to application entry."""
from typing import NamedTuple, Optional


class BootTimes(NamedTuple):
    main: Optional[int]
    advertising: Optional[int]
    ready: Optional[int]
    link: Optional[int]
    notifications: Optional[int]
    version_query: Optional[int]


def parse_boot(text: str) -> Optional[BootTimes]:
    tag, *fields = text.strip().split(",")
    if tag != "BOOT:1" or len(fields) != 6:
        return None
    try:
        values = [int(x) for x in fields]
    except ValueError:
        return None
    if any(v < -1 or v > 0x7fffffff for v in values):
        return None
    return BootTimes(*(None if v == -1 else v for v in values))
