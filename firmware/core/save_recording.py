"""Save a bounded recorder snapshot from disarmed Link maintenance."""

import os

import native_recording


def save(path, records=128):
    archive = native_recording.snapshot(records)
    output = open(path, "xb")
    try:
        with output:
            if output.write(archive) != len(archive):
                raise OSError("short recording snapshot write")
        os.sync()
    except BaseException:
        try:
            os.remove(path)
            os.sync()
        except OSError:
            pass
        raise
    return len(archive)
