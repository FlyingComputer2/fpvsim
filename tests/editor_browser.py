"""Offline smoke test. Requires Python Playwright and a Chromium browser."""
import json
import os
from pathlib import Path
import struct
from tempfile import TemporaryDirectory

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
VERTICES = [(0, 0, 0), (60, 0, 0), (0, 60, 0), (0, 0, 60)]
FACES = [(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)]


def fixture(name, binary=False, closed=True):
    faces = FACES if closed else FACES[:-1]
    if binary:
        buf = bytes(80) + struct.pack('<I', len(faces))
        for f in faces:
            buf += bytes(12) + b''.join(struct.pack('<3f', *VERTICES[i]) for i in f) + bytes(2)
    else:
        buf = ('solid test\n' + ''.join('vertex %d %d %d\n' % VERTICES[i]
                                       for f in faces for i in f) + 'endsolid test').encode()
    return dict(name=name+'.stl', mimeType='model/stl', buffer=buf)


with sync_playwright() as pw, TemporaryDirectory() as tmp:
    browser = pw.chromium.launch(executable_path=os.getenv('CHROMIUM'))
    page = browser.new_page()
    errors = []
    page.on('pageerror', lambda err: errors.append(str(err)))
    page.on('dialog', lambda dialog: dialog.accept())
    page.goto((ROOT/'editor/aircraft.html').as_uri())
    js = page.evaluate
    assert js('geometry.memory instanceof WebAssembly.Memory && parts.length===9')
    assert js('faces.length>0 && balance()!==null')
    page.set_input_files('#files', [fixture('left'), fixture('right', binary=True)])
    page.wait_for_function('parts.length===2')
    assert js('parts.map(p=>p.volume)') == [36000, 36000]
    assert js('centroids.get(parts[0])') == [15, 15, 15]
    page.fill('#rho', '1000')
    page.locator('#rho').blur()
    assert js('displayMass(parts[0])') == 36
    page.click('#solo')
    page.click('#topView')
    page.click('#paint')
    box = page.locator('#view').bounding_box()
    x, y = js('points.filter(q=>q.i===0).reduce((p,q)=>[p[0]+q.a[0]/4,p[1]+q.a[1]/4],[0,0])')
    page.mouse.click(box['x']+x, box['y']+y)
    assert js('Object.keys(parts[0].tags).length') == 1
    for i in range(2):
        page.locator('#list button').nth(i).click()
        page.click('#pick')
        x, y = js('points.find(q=>q.i===sel&&q.k===sel).a.slice(0,2)')
        page.mouse.click(box['x']+x, box['y']+y)
        assert js('current().points.length===1')
    page.click('#snap')
    assert js('parts.map(p=>world(p,p.points[0].v))')[0] == js('world(parts[1],parts[1].points[0].v)')
    with page.expect_download() as saved:
        page.click('#save')
    data = Path(tmp)/'test.json'
    saved.value.save_as(data)
    project = json.loads(data.read_text())
    project['parts'][0]['volume'] = 123
    data.write_text(json.dumps(project))
    page.click('#clear')
    page.set_input_files('#project', data)
    page.wait_for_function('parts.length===2')
    assert js('parts[0].volume===36000 && parts[1].points.length===1')
    page.set_input_files('#files', fixture('open', closed=False))
    page.wait_for_function('parts.length===3')
    assert js('parts[2].volume===null && balance()===null')
    page.set_viewport_size(dict(width=390, height=830))
    page.click('#iso')
    assert js('document.documentElement.scrollWidth<=390 && canvas.clientHeight>150')
    assert not errors, errors
    browser.close()
    print('Editor smoke test passed')
