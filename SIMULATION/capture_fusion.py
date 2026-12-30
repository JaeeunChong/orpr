import sys, time, subprocess, urllib.request, base64
from pathlib import Path
sys.path.insert(0,'.verify_tools')
from playwright.sync_api import sync_playwright
url='http://127.0.0.1:18768'
out=Path('fusion_results')
server=subprocess.Popen([sys.executable,'simulator.py','--port','18768'])
try:
    for _ in range(120):
        try:
            urllib.request.urlopen(url+'/sync').close()
            break
        except OSError: time.sleep(.5)
    with sync_playwright() as pw:
        browser=pw.chromium.launch(channel='chrome',headless=True)
        page=browser.new_page(viewport={'width':1600,'height':1150})
        page.on('pageerror',lambda e:print(e,flush=True))
        page.goto(url)
        page.wait_for_function('s && !busy')
        page.select_option('#scenario','2')
        page.wait_for_function('s.lap===2 && !busy')
        page.locator('#map').screenshot(path=out/'after.png')
        for key in ['slices','bodies']:page.check('#'+key)
        def advance(n,name):
            print(name,page.evaluate("""async n=>{
                let q;
                for(let i=0;i<n;i+=10) q=await api('/step',{mode:'demo',steps:10,compact:i+10<n});
                update(q);await $('camera').decode();return [s.pose,s.elapsed,s.layout,s.mission]}""",n),flush=True)
            (out/(name+'.jpg')).write_bytes(base64.b64decode(page.evaluate('s.camera.split(",")[1]')))
        for mode in ['Vehicle','Cone','Mixed','Random']:
            page.select_option('#obstacles',mode)
            page.wait_for_function(f"s.obstacle_mode==='{mode}' && !busy")
            advance(720,mode)
            for key in ['map','lidar']:
                page.locator('#'+key).screenshot(path=out/(mode+'_'+key+'.png'))
            if mode=='Vehicle':
                page.screenshot(path=out/'ui.png',full_page=True)
                advance(1170,'sign80')
        browser.close()
finally:
    server.terminate()
    server.wait()
