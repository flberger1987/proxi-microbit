"""Language-neutral display messages for the dashboard and offline reports.

Keep the original strings usable by existing CLI and CSV consumers. Expand
placeholders only after choosing the language, including nested messages.
"""

import json
import sys
from functools import lru_cache
from pathlib import Path

LANGUAGES = {"de": "Deutsch", "en": "English"}


@lru_cache(maxsize=2)
def catalog(language):
    if language not in LANGUAGES:
        raise ValueError(f"Unknown language {language}")
    path = Path(__file__).with_name("telemetry_gui") / "locales" / f"{language}.json"
    return json.loads(path.read_text(encoding="utf-8"))


def render(value, language):
    if (
        isinstance(value, BaseException)
        and len(value.args) == 1
        and isinstance(value.args[0], str)
    ):
        return render(value.args[0], language)
    if isinstance(value, Reading):
        return str(value).replace(".", ",") if language == "de" else str(value)
    if isinstance(value, Message):
        return render(value.template, language).format(
            *(render(arg, language) for arg in value.args)
        )
    if not isinstance(value, str):
        return str(value)
    key = value.strip()
    translated = catalog(language).get(key)
    result = value.replace(key, translated, 1) if translated is not None else value
    if sys.platform == "win32" and (translated is not None or key in catalog("en")):
        result = result.replace("Mac", "PC")
    return result


class Reading(str):
    """Locale-sensitive decimal text, never used to encode BLE or CSV data."""


class Message(str):
    """Retain a display template and its values across a live language change."""

    def __new__(cls, template, *args):
        result = super().__new__(cls, template.format(*args))
        result.template = template
        result.args = args
        return result

    def __add__(self, other):
        return Message("{}{}", self, other)

    def __radd__(self, other):
        return Message("{}{}", other, self)


def joined(separator, parts):
    values = tuple(parts)
    return Message(separator.join(["{}"] * len(values)), *values)
