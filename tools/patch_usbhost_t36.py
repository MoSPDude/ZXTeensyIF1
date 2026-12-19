#!/usr/bin/env python3
"""Preview/apply the USBHost_t36 fixes used by ZXTeensyIF1.

By default, use the library bundled with the newest installed Teensy core.
Run with --apply to update the installed library, or --check to verify it.
Original files are saved beside them with a .zxteensy-hdmi.bak suffix.
"""

import argparse
import difflib
import os
from pathlib import Path
import re
import sys


def arduino_data_directory():
    configured = os.environ.get("ARDUINO_DIRECTORIES_DATA")
    if configured:
        return Path(configured).expanduser()
    if sys.platform == "win32":
        local_app_data = os.environ.get("LOCALAPPDATA")
        if local_app_data:
            return Path(local_app_data) / "Arduino15"
        profile = Path(os.environ.get("USERPROFILE", str(Path.home())))
        return profile / "AppData" / "Local" / "Arduino15"
    if sys.platform == "darwin":
        return Path.home() / "Library" / "Arduino15"
    return Path.home() / ".arduino15"


def find_library():
    hardware = arduino_data_directory() / "packages" / "teensy" / "hardware" / "avr"
    libraries = []
    for library in hardware.glob("*/libraries/USBHost_t36"):
        if not library.is_dir():
            continue
        try:
            version = tuple(int(part) for part in library.parents[1].name.split("."))
        except ValueError:
            continue
        libraries.append((version, library))
    if not libraries:
        raise FileNotFoundError("No installed Teensy USBHost_t36 library found under %s. "
                                "Use --library PATH for a different Arduino installation." % hardware)
    return max(libraries, key=lambda item: item[0])[1]


def function_span(source, signature):
    start = source.index(signature)
    end = source.index("\n}", start) + 2
    return start, end


def patch_ehci(source):
    for name, arguments in (("start", "uint32_t microseconds"), ("stop", "")):
        start, end = function_span(source, "void USBDriverTimer::%s(%s)" % (name, arguments))
        body = source[start:end]
        disable = "\t\t" if name == "start" else "\t"
        original = disable + "__disable_irq();"
        replacement = (disable + "// Keep the Spectrum GPIO bus interrupt running.\n" +
                       disable + "bool irq_was_enabled = NVIC_IS_ENABLED(IRQ_USBHS);\n" +
                       disable + "NVIC_DISABLE_IRQ(IRQ_USBHS);")
        restore = disable + "if (irq_was_enabled) NVIC_ENABLE_IRQ(IRQ_USBHS);"
        if original in body:
            if body.count(original) != 1 or body.count("__enable_irq();") != 1:
                raise ValueError("Unexpected USBDriverTimer::" + name + " implementation")
            body = body.replace(original, replacement)
            body = body.replace(disable + "__enable_irq();", restore)
        elif replacement not in body or restore not in body:
            raise ValueError("Unrecognised USBDriverTimer::" + name + " implementation")
        if "__disable_irq" in body or "__enable_irq" in body:
            raise ValueError("Global interrupt masking remains in USBDriverTimer::" + name)
        source = source[:start] + body + source[end:]
    original = "static uint32_t periodictable[PERIODIC_LIST_SIZE] __attribute__ ((aligned(4096), used));"
    replacement = ("// NOTE: Let the linker place this table independently of LTO's shared .bss.\n"
                   "static uint32_t periodictable[PERIODIC_LIST_SIZE]\n"
                   "    __attribute__ ((aligned(4096), used, section(\".bss.usb_periodictable\")));")
    if original in source:
        if source.count(original) != 1:
            raise ValueError("Unexpected USBHost periodic schedule declaration")
        source = source.replace(original, replacement)
    elif replacement not in source:
        raise ValueError("Unrecognised USBHost periodic schedule declaration")
    return source


def patch_serial(source):
    start, end = function_span(source, "void USBSerialBase::tx_data(const Transfer_t *transfer)")
    body = source[start:end]
    original = "\telse txstate &= ~(mask | 4);"
    replacement = "\telse txstate &= ~4;"
    # Match an active statement, rather than an old statement in a comment.
    if "\n" + original in body:
        body = body.replace("\n" + original, "\n" + replacement, 1)
    elif "\n" + replacement not in body:
        raise ValueError("Unrecognised USBSerialBase::tx_data implementation")
    return source[:start] + body + source[end:]


def patch_joystick(source):
    declaration = "JoystickController::product_vendor_mapping_t JoystickController::pid_vid_mapping[] = {"
    start, end = function_span(source, declaration)
    body = source[start:end]
    # Inspect active entries so a commented example cannot suppress registration.
    entries = re.sub(r"//[^\n]*|/\*.*?\*/", "", body, flags=re.DOTALL)
    mappings = list(re.finditer(
        r"\{\s*0x2dc8\s*,\s*0x200a\s*,\s*([^{}]+)\}", entries, re.IGNORECASE))
    if mappings:
        fields = [field.strip() for field in mappings[0].group(1).split(",")]
        if len(mappings) != 1 or fields != ["XBOXONE", "false"]:
            raise ValueError("Unexpected 8BitDo M30 joystick mapping")
    else:
        # Register the M30 so its USB interface is claimed as an Xbox One controller.
        entry = "    { 0x2dc8, 0x200a, XBOXONE, false },  // 8BitDo M30 Wired Controller for Xbox One"
        body = body.replace(declaration, declaration + "\n" + entry, 1)
    return source[:start] + body + source[end:]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--library", type=Path,
                        help="USBHost_t36 path (default: newest installed Teensy core)")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--apply", action="store_true")
    mode.add_argument("--check", action="store_true")
    args = parser.parse_args()
    try:
        library = args.library.expanduser() if args.library is not None else find_library()
    except OSError as error:
        parser.error(str(error))
    print("USBHost_t36 library: " + str(library))
    changes = []
    # Validate all files before writing any of them.
    for name, patch in (("ehci.cpp", patch_ehci), ("serial.cpp", patch_serial),
                        ("joystick.cpp", patch_joystick)):
        path = library / name
        try:
            original = path.read_bytes()
            source = original.decode("utf-8").replace("\r\n", "\n")
            updated = patch(source)
        except (OSError, ValueError) as error:
            parser.error("Cannot patch %s: %s" % (path, error))
        if updated != source:
            newline = "\r\n" if b"\r\n" in original else "\n"
            changes.append((path, original, updated.replace("\n", newline).encode("utf-8")))
            if not args.check:
                print("".join(difflib.unified_diff(source.splitlines(True), updated.splitlines(True),
                                                 fromfile=str(path), tofile=str(path))), end="")
    if args.check:
        if changes:
            parser.exit(1, "USBHost_t36 ZXTeensyIF1 fixes are missing: " + ", ".join(p.name for p, _, _ in changes) + "\n")
        print("USBHost_t36 ZXTeensyIF1 fixes verified.")
    elif args.apply:
        for path, original, updated in changes:
            backup = path.with_name(path.name + ".zxteensy-hdmi.bak")
            try:
                if not backup.exists():
                    backup.write_bytes(original)
                path.write_bytes(updated)
            except OSError as error:
                parser.error("Cannot update %s: %s" % (path, error))
        print("Updated %d USBHost_t36 file(s)." % len(changes))
    elif changes:
        print("Preview only. Run again with --apply to update the installed library.")
    else:
        print("USBHost_t36 ZXTeensyIF1 fixes are already applied.")


if __name__ == "__main__":
    main()
