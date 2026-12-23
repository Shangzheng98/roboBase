"""Optional local Playwright checks. Requires the default six-scenario report."""
import argparse
import csv
import json
from pathlib import Path
import tempfile
from playwright.sync_api import sync_playwright


def run(browser, report):
    page=browser.new_page(viewport={'width':1280,'height':850},accept_downloads=True)
    page.set_default_timeout(8000)
    errors=[]
    page.on('pageerror',lambda error:errors.append(str(error)))
    page.on('request',lambda req:errors.append(req.url) if req.url.startswith(('http:','https:')) else None)
    page.goto(report.resolve().as_uri())

    def at(scene,n):
        page.wait_for_selector(f'#screens[data-frame="{n}"][data-scene="{scene}"]')
        assert page.locator('#seek').input_value()==str(n)

    def save(ext):
        page.click('#export')
        with page.expect_download() as dl:
            page.click('#'+ext)
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/('export.'+ext)
            dl.value.save_as(path)
            return path.read_bytes()

    at('travel',0)
    page.click('#jump')
    page.wait_for_selector('#screens:not([data-frame="0"])')
    page.locator('#seek').fill('43')
    at('travel',43)
    for opt in ['roi','boxes','yaw']:
        page.click('#'+opt)
        assert page.locator('#'+opt).get_attribute('aria-pressed')=='true'
    page.click('#truth')
    assert '可见' not in page.locator('#face').inner_text()
    page.click('#truth')
    page.click('#next')
    at('travel',44)
    page.click('#prev')
    at('travel',43)
    page.click('#guide')
    page.wait_for_selector('#help')
    page.keyboard.press('Escape')
    page.select_option('#speed','2')
    page.click('#play')
    page.wait_for_selector('#screens:not([data-frame="43"])')
    page.click('#play')
    for j,s in enumerate(['spin','reverse','cover','light','cross']):
        page.locator('nav button').nth([1,2,3,5,4][j]).click()
        at(s,0)
    page.evaluate("""() => {
        let el=document.querySelector('#seek');
        for(const x of [19,61,3,20,92,47]){el.value=x;el.dispatchEvent(new Event('input'))}
    }""")
    at('cross',47)
    page.wait_for_timeout(100)
    at('cross',47)
    body=json.loads(save('json'))
    assert body['id']=='cross' and len(body['frames'])==96 and 'jpg' not in body['frames'][0]
    table=list(csv.DictReader(save('csv').decode('utf8').splitlines()))
    assert len(table)==192 and table[-1]['algorithm']=='modern'
    assert sum(int(row['interpolated']) for row in table if row['algorithm']=='modern')>0
    assert save('png').startswith(b'\x89PNG')
    for width in [320,375,390,640,768,1440]:
        page.set_viewport_size({'width':width,'height':850})
        page.wait_for_timeout(70)
        assert page.evaluate('document.documentElement.scrollWidth<=innerWidth')
        assert page.evaluate("""[...document.querySelectorAll('section,nav,header .wrap')].every(
            el=>el.scrollWidth<=el.clientWidth+1)"""),width
    assert not errors,errors
    page.close()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report',type=Path)
    parser.add_argument('--chromium',default=None)
    args=parser.parse_args()
    with sync_playwright() as pw:
        b=pw.chromium.launch(executable_path=args.chromium,args=['--disable-gpu'])
        run(b,args.report)
        b.close()
    print('Six scenes, controls, seeking, all exports, mobile widths and offline mode passed.')
