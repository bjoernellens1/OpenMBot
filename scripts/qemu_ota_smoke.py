"""Verify an inactive-slot update and rollback on a disposable QEMU flash image."""

import argparse
from contextlib import contextmanager
import hashlib
import json
from pathlib import Path
import shutil
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
from time import monotonic, sleep

from openmbot import link
from scripts.probe_link_qemu import Probe, enter_maintenance
from scripts.qemu_console import boot_qemu, connect_uart, read_console, read_program, send_program


_FLASH_SIZE = 8 * 1024 * 1024
_OTA_DATA = slice(0xD000, 0xF000)
_SLOT_A = slice(0x10000, 0x310000)
_SLOT_B = slice(0x310000, 0x610000)
_BLOCK = 4096
_INTERRUPTED_BLOCKS = 3
_HASH_TIMEOUT_S = 120
_RESERVE = 32 * 1024
_VFS = slice(_SLOT_B.stop, _FLASH_SIZE)

_PARTITIONS = """import esp32, os
P=esp32.Partition
"""
_A_DATA = """with open("/ota-a.txt", "rb") as f:
    assert f.read()==b"slot A user data"
"""
_B_DATA = """with open("/ota-b.txt", "rb") as f:
    assert f.read()==b"slot B user data"
"""
_RETURN_DATA = """with open("/ota-return.txt", "rb") as f:
    assert f.read()==b"second update user data"
"""
_INSTALL = r"""import hashlib
length=os.stat("/update.bin")[6]
assert length==expected_bytes and 0<length<=0x300000-32768
h=hashlib.sha256()
with open("/update.bin","rb") as f:
    while True:
        chunk=f.read(4096)
        if not chunk:
            break
        h.update(chunk)
if h.digest().hex()!=expected_digest:
    print("reject")
else:
    blocks=(length+4095)//4096
    with open("/update.bin","rb") as f:
        end=min(block_limit,blocks)
        for index in range(0,end,16):
            size=4096*min(16,end-index)
            chunk=f.read(size)
            if len(chunk)<size:
                chunk+=b"\xff"*(size-len(chunk))
            target.writeblocks(index,chunk)
    if block_limit<blocks:
        assert P(P.BOOT).info()[4]==active.info()[4]
        print("interrupted")
    else:
        verify=hashlib.sha256()
        buffer=bytearray(4096)
        for index in range(blocks):
            target.readblocks(index,buffer)
            n=min(4096,length-4096*index)
            verify.update(memoryview(buffer)[:n])
        assert verify.digest().hex()==expected_digest
        target.set_boot()
        assert P(P.BOOT).info()[4]==target.info()[4]
        print("activate")
os.sync()
"""
_WRITE_ONE_SECTOR = """with open("/update.bin","rb") as f:
    data=f.read(4096)
assert len(data)==4096
target.writeblocks(0,data)
"""


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def update_target(active_slot):
    def info(slot):
        region = (_SLOT_A, _SLOT_B)[slot]
        return region.start, region.stop - region.start, f"ota_{slot}"

    return f"""active=P(P.RUNNING)
target=active.get_next_update()
assert active.info()[2:5]=={info(active_slot)!r}
assert target.info()[2:5]=={info(1 - active_slot)!r}
assert P(P.BOOT).info()[4]==active.info()[4]
"""


def state_offset(contents, slot, state):
    for offset in range(_OTA_DATA.start, _OTA_DATA.stop, _BLOCK):
        sequence, status = struct.unpack_from("<I20xI", contents, offset)
        if sequence not in (0, 0xFFFFFFFF) and (sequence - 1) % 2 == slot and status == state:
            return offset
    return None


def state_exists(contents, slot, state):
    return state_offset(contents, slot, state) is not None


@contextmanager
def maintenance_console(qemu, directory, stage, *, native_link=False):
    print(stage, file=sys.stderr, flush=True)
    with boot_qemu(qemu, directory, accelerated=True) as process:
        with connect_uart(directory / "console.sock", process) as uart:
            if native_link:
                probe = Probe(uart)
                probe.wait_for(link.STARTUP_DELIMITERS)
                probe.hello()
                probe.ping(stage.encode("ascii"))
                enter_maintenance(probe, {})
            else:
                read_console(uart, b">>> ", "normal boot")
            uart.sendall(b"\x01")
            read_console(uart, b"CTRL-B to exit\r\n>", "raw REPL entry")
            yield process, uart


def guest(qemu, directory, stage, program, *, timeout_s=15, native_link=False, outcome=None):
    with maintenance_console(qemu, directory, stage, native_link=native_link) as (_, uart):
        send_program(uart, _PARTITIONS + program)
        output = read_program(uart, stage, timeout_s=timeout_s)
        require(output == (stage if outcome is None else outcome),
                f"guest reported an unexpected result during {stage}: {output!r}")


def check_boot(qemu, directory, stage, slot, program="", *, native_link=False):
    guest(qemu, directory, stage,
          f"assert P(P.RUNNING).info()[4]=={slot!r}\n{program}\nos.sync()\nprint({stage!r})\n",
          native_link=native_link)


def check_install(qemu, directory, stage, image, digest, limit, *,
                  timeout_s=_HASH_TIMEOUT_S, native_link=False, active_slot=0, outcome=None):
    settings = f"expected_bytes={len(image)}\nexpected_digest={digest!r}\nblock_limit={limit}\n"
    guest(qemu, directory, stage, settings + update_target(active_slot) + _INSTALL,
          timeout_s=timeout_s, native_link=native_link, outcome=outcome)


def check_slot_write(before, after, slot, previous, payload):
    image = payload + b"\xff" * (-len(payload) % _BLOCK)
    end = slot.start + len(image)
    require(after[slot.start:end] == image and after[end:slot.stop] == before[end:slot.stop]
            and after[previous] == before[previous],
            "slot readback differs from the intended write or the previous slot changed")


def filesystem_kind(contents):
    for offset in range(0x8000, 0x9000, 32):
        magic, kind, subtype, start, size, label, _ = struct.unpack_from("<HBBII16sI", contents, offset)
        if magic != 0x50AA:
            break
        if label.rstrip(b"\x00") == b"vfs":
            require(kind == 1 and start == _VFS.start and start + size == _VFS.stop,
                    "unexpected shared vfs partition geometry")
            require(subtype in (0x81, 0x83), "unsupported shared vfs partition subtype")
            return "littlefs2" if subtype == 0x83 else "fat"
    raise RuntimeError("the boot partition table has no shared vfs partition")


def check_filesystem(directory, contents):
    if filesystem_kind(contents) == "littlefs2":
        require(b"littlefs" in contents[_VFS.start:_VFS.start + 2 * _BLOCK],
                "LittleFS v2 superblock signature is missing")
        return {"littlefs_superblock_present": True}
    vfs = directory / "vfs.img"
    vfs.write_bytes(contents[_VFS])
    subprocess.run(["fsck.fat", "-n", vfs], check=True, stdout=subprocess.DEVNULL,
                   stderr=subprocess.DEVNULL, timeout=15)
    return {"fat_consistent": True}


def stage_file(directory, kind, source, name):
    flash = directory / "flash.bin"
    if kind == "fat":
        subprocess.run(["mcopy", "-o", "-i", f"{flash}@@{_VFS.start}", source, f"::{name}"],
                       check=True, timeout=15, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        return
    try:
        from littlefs import LittleFS, LittleFSError, UserContext
    except ImportError as error:
        raise RuntimeError("the LittleFS v2 witness requires littlefs-python") from error
    volume_size = _VFS.stop - _VFS.start
    context = UserContext(volume_size)
    with flash.open("r+b") as image:
        image.seek(_VFS.start)
        context.buffer[:] = image.read(volume_size)
        fs = LittleFS(context=context, mount=False, block_size=_BLOCK, block_count=volume_size // _BLOCK,
                      read_size=32, prog_size=32, cache_size=128, lookahead_size=32, block_cycles=100)
        try:
            fs.mount()
            with source.open("rb") as candidate, fs.open(f"/{name}", "wb") as staged:
                shutil.copyfileobj(candidate, staged)
            fs.unmount()
        except LittleFSError as error:
            raise RuntimeError(f"could not stage {name} on the guest-formatted LittleFS volume: {error}") from error
        image.seek(_VFS.start)
        image.write(context.buffer)


def cut_after_flash_change(process, uart, flash, offset, before, program):
    with flash.open("rb", buffering=0) as backing:
        send_program(uart, _PARTITIONS + program)
        deadline = monotonic() + 15
        while process.poll() is None and monotonic() < deadline:
            backing.seek(offset)
            if backing.read(len(before)) != before:
                process.kill()
                process.wait(timeout=5)
                return
            sleep(0.0005)
    raise RuntimeError(f"no change to flash at {offset:#x} before the cut")


def check_power_cut(qemu, directory, staged, candidate, *, native_link_base):
    directory.mkdir()
    flash = directory / "flash.bin"
    flash.write_bytes(staged)
    erased = b"\xff" * _BLOCK
    require(staged[_SLOT_B.start:_SLOT_B.start + _BLOCK] == erased,
            "power-cut trial requires an erased target sector")

    with maintenance_console(qemu, directory, "cut-during-sector", native_link=native_link_base) as (process, uart):
        cut_after_flash_change(process, uart, flash, _SLOT_B.start, erased, update_target(0) + _WRITE_ONE_SECTOR)

    cut = flash.read_bytes()
    end = _SLOT_B.start + _BLOCK
    sector = cut[_SLOT_B.start:end]
    prefix = len(sector.rstrip(b"\xff"))
    require(0 < prefix < _BLOCK and sector[:prefix] == candidate[:prefix] and sector != candidate[:_BLOCK],
            "power cut did not leave a partially programmed candidate sector")
    require(cut[:_SLOT_B.start] == staged[:_SLOT_B.start] and cut[end:] == staged[end:],
            "power cut changed flash outside the target sector")

    check_boot(qemu, directory, "reboot-after-sector-cut", "ota_0", _A_DATA, native_link=native_link_base)
    recovered = flash.read_bytes()
    require(recovered[_OTA_DATA] == staged[_OTA_DATA] and recovered[_SLOT_A] == staged[_SLOT_A]
            and recovered[_SLOT_B] == cut[_SLOT_B], "recovery changed OTA metadata or either application slot")
    check_filesystem(directory, recovered)
    return prefix


def check_damaged_candidate(qemu, directory, activated, *, native_link_base):
    directory.mkdir()
    flash = directory / "flash.bin"
    damaged = bytearray(activated)
    damaged[_SLOT_B.start + _BLOCK] ^= 0x01
    flash.write_bytes(damaged)

    check_boot(qemu, directory, "fallback-after-slot-damage", "ota_0", _A_DATA, native_link=native_link_base)
    require(state_exists(flash.read_bytes(), 1, 1),
            "bootloader did not attempt the damaged candidate before falling back")
    check_boot(qemu, directory, "reboot-after-slot-damage", "ota_0", _A_DATA, native_link=native_link_base)
    recovered = flash.read_bytes()
    require(state_exists(recovered, 0, 2) and state_exists(recovered, 1, 4),
            "confirmed slot A did not remain selected or damaged slot B was not retired")
    require(recovered[_SLOT_A] == activated[_SLOT_A] and recovered[_SLOT_B] == damaged[_SLOT_B],
            "bootloader recovery changed the application slots")
    check_filesystem(directory, recovered)


def check_confirmation_cut(qemu, directory, activated, *, native_link_base, native_link_candidate):
    directory.mkdir()
    flash = directory / "flash.bin"
    flash.write_bytes(activated)
    erased = b"\xff" * _BLOCK
    with maintenance_console(qemu, directory, "cut-during-confirmation",
                             native_link=native_link_candidate) as (process, uart):
        pending = flash.read_bytes()
        selector = state_offset(pending, 1, 1)
        require(selector is not None and state_exists(pending, 0, 2),
                "confirmation cut requires pending slot B and confirmed slot A")
        end = selector + _BLOCK
        cut_after_flash_change(process, uart, flash, selector, pending[selector:end],
                               'assert P(P.RUNNING).info()[4]=="ota_1"\n'
                               'P.mark_app_valid_cancel_rollback()\n')

    cut = flash.read_bytes()
    require(cut[selector:end] == erased, "confirmation cut did not leave the selector sector erased")
    require(cut[:selector] == pending[:selector] and cut[end:] == pending[end:],
            "confirmation cut changed flash outside the candidate's selector sector")
    check_boot(qemu, directory, "rollback-after-confirmation-cut", "ota_0", _A_DATA + _B_DATA,
               native_link=native_link_base)
    recovered = flash.read_bytes()
    require(recovered[_OTA_DATA] == cut[_OTA_DATA] and recovered[_SLOT_A] == pending[_SLOT_A]
            and recovered[_SLOT_B] == pending[_SLOT_B],
            "confirmation recovery changed OTA metadata or either application slot")
    check_filesystem(directory, recovered)


def update_from_b(qemu, directory, confirmed, path, candidate, *, native_link_b, kind):
    flash = directory / "flash.bin"
    stage_file(directory, kind, path, "update.bin")
    digest = hashlib.sha256(candidate).hexdigest()
    files = _A_DATA + _B_DATA
    check_install(qemu, directory, "return-interrupted", candidate, digest, _INTERRUPTED_BLOCKS,
                  native_link=native_link_b, active_slot=1, outcome="interrupted")
    interrupted = flash.read_bytes()
    check_slot_write(confirmed, interrupted, _SLOT_A, _SLOT_B, candidate[:_INTERRUPTED_BLOCKS * _BLOCK])
    require(interrupted[_OTA_DATA] == confirmed[_OTA_DATA], "interrupted return update changed the selector")
    check_boot(qemu, directory, "boot-b-after-return-interruption", "ota_1", files, native_link=native_link_b)

    check_install(qemu, directory, "return-activate", candidate, digest, 0x300000 // _BLOCK,
                  timeout_s=900, native_link=native_link_b, active_slot=1, outcome="activate")
    activated = flash.read_bytes()
    check_slot_write(confirmed, activated, _SLOT_A, _SLOT_B, candidate)
    require(state_exists(activated, 0, 0) and state_exists(activated, 1, 2),
            "slot A was not selected or confirmed slot B was lost")
    check_boot(qemu, directory, "return-unconfirmed-boot", "ota_0", files + """with open("/ota-return.txt", "wb") as f:
    f.write(b"second update user data")
""", native_link=True)
    require(state_exists(flash.read_bytes(), 0, 1), "return candidate was not pending verification")
    files += _RETURN_DATA
    check_boot(qemu, directory, "return-rolled-back", "ota_1", files, native_link=native_link_b)
    rolled_back = flash.read_bytes()
    require(state_exists(rolled_back, 0, 4) and state_exists(rolled_back, 1, 2),
            "return candidate was not retired or slot B lost confirmation")

    check_boot(qemu, directory, "return-select-again", "ota_1", files + 'P("ota_0").set_boot()\n',
               native_link=native_link_b)
    check_boot(qemu, directory, "return-confirmed", "ota_0", files + "P.mark_app_valid_cancel_rollback()\n",
               native_link=True)
    check_boot(qemu, directory, "return-persisted-after-reboot", "ota_0", files, native_link=True)
    persisted = flash.read_bytes()
    require(persisted[_SLOT_A] == activated[_SLOT_A] and persisted[_SLOT_B] == confirmed[_SLOT_B]
            and state_exists(persisted, 0, 2), "return confirmation changed an image or did not persist")
    return {"candidate_bytes": len(candidate), "interrupted_blocks": _INTERRUPTED_BLOCKS,
            "recovery_slot": "ota_1", "confirmed_slot": "ota_0", "previous_slot_unchanged": True,
            "user_data_preserved": True, **check_filesystem(directory, persisted)}


def run(qemu, directory, base, candidate_path, candidate, report, *,
        candidate_on_fat=False, native_link_base=False, native_link_candidate=False,
        return_path=None, return_candidate=None):
    flash = directory / "flash.bin"
    flash.write_bytes(base)
    kind = filesystem_kind(base)
    report["shared_filesystem"] = kind
    was_blank = kind == "littlefs2" and all(byte == 0xff for byte in base[_VFS])
    if kind == "fat":
        require(state_exists(base, 0, 2), "slot A must start confirmed")
    if candidate_on_fat:
        filesystem = f"{flash}@@{_VFS.start}"
        extracted = directory / "staged-update.bin"
        subprocess.run(["mcopy", "-i", filesystem, "::update.bin", extracted],
                       check=True, timeout=15, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        require(extracted.read_bytes() == candidate, "FAT candidate differs from the reference image")
    elif kind == "fat":
        stage_file(directory, kind, candidate_path, "update.bin")
    check_boot(qemu, directory, "start", "ota_0", """assert P(P.BOOT).info()[4]=="ota_0"
assert "ota-a.txt" not in os.listdir("/") and "ota-b.txt" not in os.listdir("/")
with open("/ota-a.txt","wb") as f:
    f.write(b"slot A user data")
""", native_link=native_link_base)
    started = flash.read_bytes()
    require(state_exists(started, 0, 2), "slot A must start confirmed")
    require(started[_SLOT_A] == base[_SLOT_A] and started[_SLOT_B] == base[_SLOT_B],
            "first boot changed an application slot")
    filesystem_report = check_filesystem(directory, started)
    if kind == "littlefs2":
        report["littlefs_formatted_on_first_boot"] = was_blank
        stage_file(directory, kind, candidate_path, "update.bin")
    base = started

    check_install(qemu, directory, "reject", candidate, "0" * 64, 0, native_link=native_link_base)
    current = flash.read_bytes()
    require(current[_OTA_DATA] == base[_OTA_DATA] and current[_SLOT_B] == base[_SLOT_B],
            "rejected update modified OTA metadata or slot B")
    report["bad_digest_rejected_without_writes"] = True

    prefix = check_power_cut(qemu, directory / "sector-cut", current, candidate, native_link_base=native_link_base)
    report["power_cut_during_sector"] = {
        "programmed_prefix_bytes": prefix,
        "sector_bytes": _BLOCK,
        "recovery_slot": "ota_0",
        "user_data_preserved": True,
        **filesystem_report,
    }

    digest = hashlib.sha256(candidate).hexdigest()
    check_install(qemu, directory, "interrupted", candidate, digest, _INTERRUPTED_BLOCKS,
                  native_link=native_link_base)
    current = flash.read_bytes()
    prefix_size = _INTERRUPTED_BLOCKS * _BLOCK
    check_slot_write(base, current, _SLOT_B, _SLOT_A, candidate[:prefix_size])
    require(current[_OTA_DATA] == base[_OTA_DATA], "interrupted write changed the selector")
    check_boot(qemu, directory, "restart-after-interruption", "ota_0", _A_DATA, native_link=native_link_base)
    report["interrupted_blocks"] = _INTERRUPTED_BLOCKS

    print("Writing and reading back the candidate can take several minutes.", file=sys.stderr)
    check_install(qemu, directory, "activate", candidate, digest, 0x300000 // _BLOCK,
                  timeout_s=900, native_link=native_link_base)
    current = flash.read_bytes()
    check_slot_write(base, current, _SLOT_B, _SLOT_A, candidate)
    require(state_exists(current, 1, 0), "slot B did not become the next boot")
    report["inactive_readback_matches"] = True

    check_damaged_candidate(qemu, directory / "damaged-candidate", current, native_link_base=native_link_base)
    report["damaged_candidate_recovery"] = {
        "byte_offset_in_slot": _BLOCK,
        "first_boot": "ota_0",
        "second_boot": "ota_0",
        "ota_1_state_after_reboot": "aborted",
        "user_data_preserved": True,
        **filesystem_report,
    }

    check_boot(qemu, directory, "unconfirmed-boot", "ota_1", _A_DATA + """with open("/ota-b.txt","wb") as f:
    f.write(b"slot B user data")
""", native_link=native_link_candidate)
    require(state_exists(flash.read_bytes(), 1, 1), "slot B was not pending verification")
    check_boot(qemu, directory, "rolled-back", "ota_0", _A_DATA + _B_DATA, native_link=native_link_base)
    current = flash.read_bytes()
    require(state_exists(current, 1, 4) and state_exists(current, 0, 2),
            "bootloader did not roll back to confirmed slot A")
    report["rollback_before_confirmation"] = True

    check_boot(qemu, directory, "select-again", "ota_0", _A_DATA + _B_DATA + 'P("ota_1").set_boot()\n',
               native_link=native_link_base)
    check_confirmation_cut(qemu, directory / "confirmation-cut", flash.read_bytes(),
                           native_link_base=native_link_base, native_link_candidate=native_link_candidate)
    report["power_cut_during_confirmation"] = {
        "erased_selector_bytes": _BLOCK,
        "recovery_slot": "ota_0",
        "user_data_preserved": True,
        **filesystem_report,
    }
    check_boot(qemu, directory, "confirmed-boot", "ota_1", _A_DATA + _B_DATA
               + "P.mark_app_valid_cancel_rollback()\n", native_link=native_link_candidate)
    check_boot(qemu, directory, "persisted-after-reboot", "ota_1", _A_DATA + _B_DATA,
               native_link=native_link_candidate)
    current = flash.read_bytes()
    require(current[_SLOT_A] == base[_SLOT_A] and state_exists(current, 1, 2),
            "slot A changed or confirmed B did not persist")
    report["confirmed_boot_persisted"] = True

    report["previous_slot_unchanged"] = True
    report.update(check_filesystem(directory, current))
    if return_path is not None:
        report["return_update"] = update_from_b(qemu, directory, current, return_path, return_candidate,
                                                 native_link_b=native_link_candidate, kind=kind)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--qemu", required=True, help="Espressif qemu-system-xtensa executable")
    parser.add_argument("--flash", required=True, type=Path, help="prepared private 8 MiB emulated flash")
    parser.add_argument("--candidate", required=True, type=Path, help="second local application .bin")
    parser.add_argument("--candidate-on-fat", action="store_true",
                        help="verify and reuse /update.bin already present on the image's FAT volume")
    parser.add_argument("--native-link-base", action="store_true",
                        help="enter base maintenance over native Link when booting slot A")
    parser.add_argument("--native-link-candidate", action="store_true",
                        help="enter candidate maintenance over native Link when booting slot B")
    parser.add_argument("--return-candidate", type=Path,
                        help="distinct native Link image to install in slot A after confirming slot B")
    args = parser.parse_args()
    report = {"passed": False}
    try:
        qemu = shutil.which(args.qemu)
        require(qemu, "Espressif QEMU is required")
        require(args.flash.is_file() and args.flash.stat().st_size == _FLASH_SIZE,
                "--flash must be an 8 MiB file")
        maximum = _SLOT_B.stop - _SLOT_B.start - _RESERVE
        require(args.candidate.is_file() and _INTERRUPTED_BLOCKS * _BLOCK < args.candidate.stat().st_size <= maximum,
                "--candidate must be larger than three blocks and fit the reserved slot budget")
        base = args.flash.read_bytes()
        kind = filesystem_kind(base)
        if kind == "fat":
            require(all(shutil.which(tool) for tool in ("mcopy", "fsck.fat")),
                    "the FAT witness requires mcopy and fsck.fat")
        elif args.candidate_on_fat:
            raise RuntimeError("--candidate-on-fat requires a FAT image")
        candidate = args.candidate.read_bytes()
        require(candidate[0] == 0xE9 and base[_SLOT_A.start:_SLOT_A.start + len(candidate)] != candidate,
                "candidate must be a distinct ESP32 application image")
        require(base[_SLOT_B] == b"\xff" * (_SLOT_B.stop - _SLOT_B.start),
                "emulated slot B must start erased")
        return_candidate = None
        if args.return_candidate is not None:
            require(args.return_candidate.is_file() and
                    _INTERRUPTED_BLOCKS * _BLOCK < args.return_candidate.stat().st_size <= maximum,
                    "--return-candidate must be larger than three blocks and fit the reserved slot budget")
            return_candidate = args.return_candidate.read_bytes()
            original = base[_SLOT_A.start:_SLOT_A.start + len(return_candidate)]
            require(return_candidate[0] == 0xE9 and return_candidate not in (original, candidate),
                    "--return-candidate must be an ESP32 application distinct from both earlier images")
        report["candidate_bytes"] = len(candidate)
        report["candidate_source"] = ("existing_fat_file" if args.candidate_on_fat else
                                      "host_littlefs_copy" if kind == "littlefs2" else "host_copy")
        report["native_link"] = {"ota_0": args.native_link_base, "ota_1": args.native_link_candidate}
        with TemporaryDirectory(prefix="mbot-ota-") as scratch:
            run(str(Path(qemu).resolve()), Path(scratch), base, args.candidate.resolve(), candidate, report,
                candidate_on_fat=args.candidate_on_fat, native_link_base=args.native_link_base,
                native_link_candidate=args.native_link_candidate, return_path=args.return_candidate,
                return_candidate=return_candidate)
        require(args.flash.read_bytes() == base, "source flash image changed")
        report["passed"] = True
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        report["error"] = str(error)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
