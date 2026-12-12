# trunk-ignore-all(flake8/F821)
# trunk-ignore-all(ruff/F821)
from pathlib import Path

Import("env")

source = (
    Path(env.subst("$PROJECT_LIBDEPS_DIR"))
    / env.subst("$PIOENV")
    / "ESP8266Audio"
    / "src"
    / "AudioOutputI2S.cpp"
)
if source.exists():
    data = source.read_bytes()
    newline = b"\r\n" if b"\r\n" in data else b"\n"

    # The pinned library continues into i2s_set_pin() even if the driver was never installed.
    original = (
        b'        audioLogger->println("ERROR: Unable to install I2S drives\\n");'
        + newline
    )
    patched = original + b"        return false;" + newline
    if data.count(patched) != 1:
        if data.count(original) != 1:
            raise RuntimeError("Unexpected ESP8266Audio I2S driver install code")
        source.write_bytes(data.replace(original, patched, 1))
