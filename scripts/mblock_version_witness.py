"""Exercise the web editor's firmware check with a simulated CyberPi."""

import argparse
import json
from pathlib import Path
import re


def observe_editor_version(version, expected):
    from playwright.sync_api import sync_playwright

    fixture = Path(__file__).with_name("mblock_serial_fixture.js").read_text(encoding="utf-8")
    initialization = f"globalThis.openmbotFixtureVersion = {json.dumps(version)};\n{fixture}"
    with sync_playwright() as driver, driver.chromium.launch(channel="chrome", headless=True) as browser:
        page = browser.new_page(locale="en-US")
        page.route("https://www.googletagmanager.com/**", lambda route: route.abort())
        page.route("https://www.google-analytics.com/**", lambda route: route.abort())
        page.add_init_script(initialization)
        observed = {}

        def observe(message):
            match = re.fullmatch(r"current (device|support) version: \[(\d+), (\d+), (\d+)\]", message.text)
            if match:
                observed[match[1]] = ".".join(match.group(2, 3, 4))

        page.on("console", observe)
        page.goto("https://ide.mblock.cc/", wait_until="domcontentloaded", timeout=20_000)
        serial = page.get_by_text("Serial", exact=True).first
        serial.wait_for(timeout=15_000)
        banner = page.get_by_role("button", name="Agree", exact=True)
        if banner.is_visible():
            banner.click(timeout=5_000)
        serial.click(timeout=5_000)
        connected = page.get_by_text("Device connected", exact=True)
        connected.wait_for(timeout=15_000)
        with page.expect_console_message(lambda message: message.text.startswith("current support version:"),
                                         timeout=15_000):
            page.get_by_text("Live", exact=True).first.click(timeout=5_000)
        if not connected.is_visible() or observed != {"device": version, "support": expected}:
            raise RuntimeError(f"unexpected connection or firmware comparison: {observed}")
        return {"web_editor_connected": True, "mock_device_firmware": observed["device"],
                "editor_supported_firmware": observed["support"], "version_matches": version == expected}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--firmware-version", required=True, help="version reported by the simulated CyberPi")
    parser.add_argument("--expected", required=True, help="current firmware version listed by mBlock")
    args = parser.parse_args()
    if not all(re.fullmatch(r"\d{2}\.\d{2}\.\d{3}", version)
               for version in (args.firmware_version, args.expected)):
        parser.error("versions must have the form 44.01.016")
    print(json.dumps(observe_editor_version(args.firmware_version, args.expected), indent=2))


if __name__ == "__main__":
    main()
