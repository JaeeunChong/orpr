"""Optional UI smoke test using local Chrome, isolated localhost process."""
import subprocess
import json
import sys
import time
import urllib.request
from pathlib import Path

sys.path.insert(0,str(Path(__file__).parent/'.verify_tools'))
from playwright.sync_api import sync_playwright

url='http://127.0.0.1:18765'
server=subprocess.Popen([sys.executable,'simulator.py','--port','18765'])
try:
    for _ in range(90):
        if server.poll() is not None:
            raise RuntimeError('server exited')
        try:
            with urllib.request.urlopen(url+'/sensors',timeout=2) as response:
                assert response.status==200
            break
        except OSError:
            time.sleep(.5)
    with sync_playwright() as pw:
        browser=pw.chromium.launch(channel='chrome',headless=True)
        page=browser.new_page(viewport={'width':1440,'height':1050})
        errors=[]
        page.on('pageerror',lambda e: errors.append(str(e)))
        page.goto(url)
        page.wait_for_function("s && document.querySelector('#camera').naturalHeight===480")
        page.click('#manual')
        page.keyboard.down('ArrowUp')
        page.wait_for_function('s.speed_command>90')
        page.keyboard.up('ArrowUp')
        page.click('#pause')
        page.wait_for_function("!busy && s.speed_command===90")
        page.select_option('#scenario','2')
        page.wait_for_function("!busy && s.lap===2 && s.objects.length===24")
        page.select_option('#rate','fast')
        page.wait_for_function("!busy && s.rate==='fast'")
        page.click('#demo')
        page.wait_for_function("s.lap===2 && s.mode==='demo' && s.speed>0 && s.target")
        page.click('#pause')
        page.wait_for_function("!busy && s.mode==='paused'")
        page.click('#visual')
        page.click('#demo')
        page.wait_for_function("!busy && s.running && s.elapsed>2")
        page.click('#pause')
        page.wait_for_function("!busy && !s.running")
        page.click('#visual')
        page.wait_for_function("!busy && s.target===null")
        page.select_option('#rate','realtime')
        page.wait_for_function("!busy && s.rate==='realtime'")
        page.click('#random')
        page.wait_for_function('!busy && s.objects[0].x!==1.33')
        page.click('#reset')
        page.wait_for_function('!busy && s.objects[0].x===1.33')
        page.click('#signal')
        page.wait_for_function("!busy && s.signal==='green'")
        page.click('#algorithm')
        page.wait_for_function("s.status_text.includes('todo') && s.elapsed>0")
        page.click('#pause')
        page.wait_for_function("!busy && s.mode==='paused'")
        page.click('#record')
        page.wait_for_function("!busy && s.recording")
        page.click('#record')
        page.wait_for_function("!busy && !s.recording")
        page.select_option('#scenario','3')
        page.wait_for_function("!busy && s.scenario===3 && s.objects.length===21 && s.signal==='green'")
        page.click('#automatic')
        page.wait_for_function("!busy && !s.auto_green")
        page.click('#start')
        page.wait_for_function("s.mission==='LAP1_RUNNING' && s.elapsed>0.3")
        page.click('#pause')
        page.wait_for_function("!busy && s.mode==='paused'")
        page.click('#reset')
        page.wait_for_function("!busy && s.mission==='READY' && s.events.length===0 && s.elapsed===0")
        page.click('#path1')
        page.click('#path2')
        page.click('#path2')
        page.click('#path1')
        page.click('#record')
        page.wait_for_function("!busy && s.recording")
        page.evaluate("document.activeElement.blur()")
        start=time.perf_counter()
        page.keyboard.press('Enter')
        page.wait_for_function("s.elapsed>0 && s.mode==='demo'")
        page.wait_for_function("s.lap===2 && s.mission==='LAP2_CONE_ZONE' && s.speed>0", timeout=200000)
        page.screenshot(path='fusion_results/expert_driving.png',full_page=True)
        page.wait_for_function("s.finished || s.collision",timeout=300000)
        assert page.evaluate("s.mission==='RACE_FINISHED' && s.zone_pass && !s.collision && s.speed<0.0001")
        duration=time.perf_counter()-start
        report=page.evaluate("({wall:s.wall,average:s.average_rtf,rtf:s.rtf,sim:s.elapsed,wait:s.wait_s,ir:s.ir_total,zone:s.zone_time,frames:s.frames,departures:s.departures,collision:s.collision,laps:s.lap_times,events:s.events})")
        report['browser_wall']=duration
        report['browser_rtf']=report['sim']/duration
        print('PASS one Enter FULL RACE',page.evaluate('[s.ir_total,s.zone_time,s.departures]'))
        page.screenshot(path='fusion_results/expert_finished.png',full_page=True)
        page.click('#record')
        page.wait_for_function("!busy && !s.recording")
        report['events']=page.evaluate('s.events')
        Path('fusion_results/rtf_full_web.json').write_text(json.dumps(report,indent=2))
        print('browser_rtf',report['browser_rtf'],flush=True)
        assert not errors,errors
        print('PASS Chrome, manual, pause, LAP 2, shuffle, reset, signal, algorithm, log')
        browser.close()
finally:
    server.terminate()
    server.wait(timeout=10)
