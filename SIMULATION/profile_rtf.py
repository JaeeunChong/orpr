"""Reproducible warm benchmarks. Run from the project root with the venv."""
import sys, json, time, subprocess, urllib.request, io
from pathlib import Path
from collections import defaultdict
from time import perf_counter as clock
from statistics import mean

def core():
    import simulator as sim
    from expert import Expert
    s=sim.RaceSim()
    for _ in range(10):
        s.step(mode='demo')
    measurements=defaultdict(list)
    def wrap(obj,attr,key):
        fn=getattr(obj,attr)
        def timed(*args,**kw):
            start=clock()
            result=fn(*args,**kw)
            measurements[key].append((clock()-start)*1000)
            return result
        setattr(obj,attr,timed)
    wrap(s.env,'step','gym')
    wrap(s.camera,'render','camera')
    wrap(sim,'scan_at','lidar')
    wrap(s,'demo','control')
    wrap(s,'contact','contact')
    wrap(sim,'outside','footprint')
    wrap(Expert,'__init__','planning')
    wrap(s,'step','step')
    for k in ('sensor','control','evaluate'):
        wrap(sim.Recorder,k,'log_'+k)
    runs=[]
    for log in [False,True]:
        measurements.clear()
        s.reset(2)
        if log:
            s.record(True)
        plan=measurements['planning'][0]
        measurements.clear()
        start=clock()
        for _ in range(180):
            s.step(mode='demo')
        loop=clock()-start
        writer=s.log
        s.record(False)
        wall=clock()-start
        data={k:[len(v),mean(v),sum(v)] for k,v in measurements.items()}
        runs.append(dict(log=log,sim=s.t,wall=wall,loop=loop,rtf=s.t/wall,planning=plan,
                         timings=data,writer_ms=getattr(writer,'write_ms',None),seq=s.seq))
        print(runs[-1],flush=True)
    packets=[]
    for _ in range(50):
        start=clock()
        packet=s.state()
        t1=clock()
        body=json.dumps(packet).encode()
        packets.append([(t1-start)*1000,(clock()-t1)*1000,len(body)])
    summary=[mean(x) for x in zip(*packets)]
    print('state_ms, json_ms, bytes',summary,flush=True)
    return dict(runs=runs,packet=summary)

def browser(variant,slow=False):
    sys.path.insert(0,str(Path('.verify_tools').resolve()))
    from playwright.sync_api import sync_playwright
    proc=subprocess.Popen([sys.executable,'simulator.py','--port','18766'])
    url='http://127.0.0.1:18766'
    try:
        for _ in range(90):
            if proc.poll() is not None:raise RuntimeError('server exited')
            try:
                with urllib.request.urlopen(url+'/state',timeout=2):break
            except OSError:time.sleep(.35)
        with sync_playwright() as pw:
            browser=pw.chromium.launch(channel='chrome',headless=True)
            page=browser.new_page(viewport={'width':1440,'height':1050})
            if slow:
                page.add_init_script('''const nativeInterval=window.setInterval.bind(window);
                    window.setInterval=(f,ms,...args)=>nativeInterval(f,ms===100?240:ms,...args);''')
            page.goto(url)
            page.wait_for_function('s && !busy')
            page.select_option('#scenario','2')
            page.wait_for_function('s.lap===2 && !busy')
            if slow:
                page.click('#record')
                page.wait_for_function('s.recording && !busy')
            page.evaluate("""() => {
                window.paint=[]; window.roundtrip=[]; window.times=[];
                const originalDraw=draw, originalApi=api;
                draw=q=>{let a=performance.now();originalDraw(q);paint.push(performance.now()-a);times.push([a,q.elapsed])};
                api=async(...args)=>{let a=performance.now();let response=await originalApi(...args);roundtrip.push(performance.now()-a);return response};
                performance.clearResourceTimings();
                document.querySelector('#demo').click()
            }""")
            page.wait_for_function('s.elapsed>=6',timeout=60000)
            result=page.evaluate("""() => {
                const avg=a=>a.reduce((a,b)=>a+b,0)/a.length;
                const packets=performance.getEntriesByType('resource').filter(r=>r.name.includes('/step')||r.name.includes('/view'));
                const wall=(times.at(-1)[0]-times[0][0])/1000,sim=times.at(-1)[1]-times[0][1];
                return {wall,sim,rtf:sim/wall,draw_ms:avg(paint),request_ms:avg(roundtrip),bytes:avg(packets.map(p=>p.encodedBodySize)),frames:times.length,interval_ms:wall*1000/(times.length-1)}
            }""")
            page.click('#pause')
            page.wait_for_function("!busy && s.mode==='paused'")
            if slow:
                page.click('#record')
                page.wait_for_function('!busy && !s.recording')
            browser.close()
            print(result,flush=True)
            return result
    finally:
        proc.terminate()
        proc.wait(timeout=10)

if __name__=='__main__':
    tag=sys.argv[1]
    output={'core':core(),'browser':browser(tag),'slow_poll_log':browser(tag,True)}
    Path('rtf_'+tag+'.json').write_text(json.dumps(output,indent=2))
