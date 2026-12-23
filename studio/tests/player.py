"""Optional offline UI smoke test. Run against the complete default red demo."""
import argparse
import csv
import json
from pathlib import Path
import tempfile
from playwright.sync_api import sync_playwright


def test(browser, url):
    page = browser.new_page(viewport={"width": 1280, "height": 900}, accept_downloads=True)
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))
    page.on("request", lambda r: errors.append(r.url) if r.url.startswith(("http:", "https:")) else None)
    page.set_default_timeout(10000)
    page.goto(url)

    def at(i):
        page.wait_for_selector(f'#screens[data-index="{i}"]')
        assert page.locator('#seek').input_value() == str(i)

    def scrub(i):
        page.locator('#seek').evaluate(
            "(el, i) => {el.value=i; el.dispatchEvent(new Event('input'));}", i)
        at(i)

    def save(kind, destination):
        page.click('#export')
        with page.expect_download() as download:
            page.click('#' + kind + 'Save')
        download.value.save_as(destination)
        return download.value.suggested_filename

    at(0)
    assert page.locator('#oldState').inner_text() == "已检出"
    assert page.locator('#newState').inner_text().startswith("已检出")
    page.click('#chapters button:nth-child(3)')
    at(118)
    page.click('#chapters button:nth-child(2)')
    at(75)
    page.click('#chapters button:nth-child(1)')
    at(0)
    page.click('#next')
    at(1)
    page.keyboard.press("ArrowLeft")
    at(0)
    page.click('#jump')
    page.wait_for_function('Number(document.querySelector("#screens").dataset.index) > 0')
    assert page.locator('#oldState').inner_text() == "未检出"
    assert page.locator('#newState').inner_text().startswith("已检出")
    page.click('#stack')
    assert not page.locator('#right').is_visible()
    page.click('#roi')
    assert page.get_attribute('#roi', 'aria-pressed') == "true"
    page.keyboard.press('v')
    page.keyboard.press('r')
    assert page.locator('#right').is_visible()
    page.click('#play')
    page.wait_for_timeout(300)
    page.click('#play')
    assert page.get_attribute('#play', 'aria-label') == "播放"
    page.select_option('#speed', '2')
    page.click('#loop')
    scrub(141)
    page.click('#play')
    at(143)
    page.wait_for_selector('#play[aria-label="播放"]')
    # Only the most recent request should win, even with uncached images.
    page.evaluate("""() => { const el = document.querySelector('#seek');
        for (const i of [72,18,1,100,75]) { el.value=i; el.dispatchEvent(new Event('input')); }}""")
    at(75)
    page.wait_for_timeout(200)
    at(75)
    with tempfile.TemporaryDirectory() as tmp:
        file = Path(tmp) / "data"
        save('json', file)
        data = json.loads(file.read_text())
        assert len(data["frames"]) == 144 and "jpg" not in data["frames"][0]
        save('csv', file)
        with file.open() as handle:
            rows = list(csv.DictReader(handle))
        assert len(rows) == 144 and rows[75]["frame"] == "75"
        assert sum(int(r['one_sided']) for r in rows) == int(page.inner_text('#diffCount'))
        assert save('picture', file).endswith('75.png')
        assert file.read_bytes().startswith(b'\x89PNG')
    for width in (320, 375, 390, 768, 1440):
        page.set_viewport_size({"width": width, "height": 830})
        for action in ('stack','split'):
            page.click('#' + action)
            assert page.evaluate('document.documentElement.scrollWidth <= innerWidth'), width
    assert not errors, errors
    page.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", type=Path)
    parser.add_argument("--chromium", default=None)
    args = parser.parse_args()
    with sync_playwright() as pw:
        browser = pw.chromium.launch(executable_path=args.chromium)
        test(browser, args.report.resolve().as_uri())
        browser.close()
    print("Playback, seek order, mobile layout and all three exports passed.")
