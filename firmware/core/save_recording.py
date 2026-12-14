"""Save a bounded recorder snapshot from disarmed Link maintenance."""

import errno
import os

import native_recording


def _require_absent(path):
    try:
        os.stat(path)
    except OSError as error:
        if error.args[0] != errno.ENOENT:
            raise
    else:
        raise OSError(errno.EEXIST)


def save(path, records=128):
    suffix = b".part" if isinstance(path, bytes) else ".part"
    if path.lower().endswith(suffix):
        raise ValueError("snapshot path uses the staging suffix")
    archive = native_recording.snapshot(records)
    _require_absent(path)
    staged = path + suffix
    output = open(staged, "xb")
    try:
        with output:
            if output.write(archive) != len(archive):
                raise OSError("short recording snapshot write")
        os.sync()
        # MicroPython's FAT rename can replace an existing destination.
        _require_absent(path)
        os.rename(staged, path)
    except BaseException:
        try:
            os.remove(staged)
            os.sync()
        except OSError:
            pass
        raise
    os.sync()
    return len(archive)
