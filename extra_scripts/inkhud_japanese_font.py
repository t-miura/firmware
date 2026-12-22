#!/usr/bin/env python3
# trunk-ignore-all(ruff/F821)
# trunk-ignore-all(flake8/F821): For SConstruct imports

from pathlib import Path

Import("env")

font_source = env.GetProjectOption("custom_meshtastic_japanese_font", None)
if not font_source:
    raise RuntimeError("InkHUD Japanese font source is not configured")

project_dir = Path(env.subst("$PROJECT_DIR"))
font_path = (project_dir / font_source).resolve()
if not font_path.is_file():
    raise RuntimeError(f"Japanese font file not found: {font_path}")


def decode_bdf_encoding(encoding):
    if encoding < 0:
        return None
    row, cell = encoding >> 8, encoding & 0xFF
    if 0x21 <= row <= 0x7E and 0x21 <= cell <= 0x7E:
        try:
            decoded = bytes((row + 0x80, cell + 0x80)).decode("euc_jp")
            return ord(decoded) if len(decoded) == 1 else None
        except UnicodeDecodeError:
            return None
    return encoding


glyphs = {}
ascent, descent = 10, 2
glyph = None
bitmap_rows = None
for line in font_path.read_text(encoding="ascii").splitlines():
    if line.startswith("FONT_ASCENT "):
        ascent = int(line.split()[1])
    elif line.startswith("FONT_DESCENT "):
        descent = int(line.split()[1])
    elif line.startswith("STARTCHAR "):
        glyph = {}
        bitmap_rows = None
    elif glyph is not None and line.startswith("ENCODING "):
        glyph["codepoint"] = decode_bdf_encoding(int(line.split()[1]))
    elif glyph is not None and line.startswith("DWIDTH "):
        glyph["advance"] = int(line.split()[1])
    elif glyph is not None and line.startswith("BBX "):
        glyph["width"], glyph["height"], glyph["offset_x"], glyph["offset_y"] = map(
            int, line.split()[1:]
        )
    elif glyph is not None and line == "BITMAP":
        bitmap_rows = []
    elif glyph is not None and line == "ENDCHAR":
        codepoint = glyph.get("codepoint")
        if codepoint is not None and codepoint > 0x7F:
            width, height = glyph["width"], glyph["height"]
            stride = (width + 7) // 8
            raw_bitmap = b"".join(bytes.fromhex(row) for row in bitmap_rows or [])
            if width <= 0 or height <= 0 or len(raw_bitmap) != stride * height:
                raise RuntimeError(
                    f"Invalid Japanese glyph bitmap for U+{codepoint:04X}"
                )
            glyphs[codepoint] = dict(glyph, bitmap=raw_bitmap, bitmap_stride=stride)
        glyph = None
        bitmap_rows = None
    elif glyph is not None and bitmap_rows is not None:
        bitmap_rows.append(line)

selected = [glyphs[codepoint] for codepoint in sorted(glyphs)]
if not selected:
    raise RuntimeError(f"No Japanese glyphs found in {font_path}")

bitmap = bytearray()
for glyph in selected:
    glyph["bitmap_offset"] = len(bitmap)
    bitmap.extend(glyph["bitmap"])

header_lines = [
    "#pragma once",
    "#include <cstddef>",
    "#include <cstdint>",
    "namespace {",
    "struct InkHUDJapaneseGlyph {",
    "    uint32_t codepoint, bitmapOffset;",
    "    uint16_t advance, width, height, bitmapStride;",
    "    int16_t offsetX, offsetY;",
    "};",
    f"static constexpr uint16_t inkHUDJapaneseAscent = {ascent};",
    f"static constexpr uint16_t inkHUDJapaneseDescent = {descent};",
    "static const uint8_t inkHUDJapaneseBitmap[] = {",
]
for offset in range(0, len(bitmap), 24):
    header_lines.append(
        "    "
        + ", ".join(f"0x{byte:02X}" for byte in bitmap[offset : offset + 24])
        + ","
    )
header_lines.extend(
    ["};", "static const InkHUDJapaneseGlyph inkHUDJapaneseGlyphs[] = {"]
)
for glyph in selected:
    header_lines.append(
        f"    {{{glyph['codepoint']}u, {glyph['bitmap_offset']}u, {glyph['advance']}, {glyph['width']}, "
        f"{glyph['height']}, {glyph['bitmap_stride']}, {glyph['offset_x']}, {glyph['offset_y']}}},"
    )
header_lines.extend(["};", "}"])

build_dir_value = env.subst("$BUILD_DIR")
if not build_dir_value:
    raise RuntimeError(
        "PlatformIO build directory is unavailable for Japanese font generation"
    )
build_dir = Path(build_dir_value)
build_dir.mkdir(parents=True, exist_ok=True)
(build_dir / "inkhud_japanese_font.h").write_text(
    "\n".join(header_lines) + "\n", encoding="utf-8"
)
env.Append(CPPPATH=[str(build_dir)], CPPDEFINES=["MESHTASTIC_INKHUD_JAPANESE_FONT"])
