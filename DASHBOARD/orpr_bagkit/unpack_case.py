"""Turn a downloaded case into readable tables and JPEGs. Uses only Python stdlib."""
import argparse,base64,csv,json,io
from pathlib import Path
def unpack(src,dest):
    data=json.loads(src.read_text(encoding='utf8'))
    if not all(k in data for k in ('frames','scans','traces','window_s','event_s')):
        raise ValueError('Codex용 구간 JSON이 필요합니다.')
    dest.mkdir(parents=True,exist_ok=False)
    with (dest/'frames.csv').open('w',encoding='utf8',newline='') as f:
        rows=csv.writer(f);rows.writerow(['bag_s','bright_pct','gray_mean','header_ns','sample'])
        for i,(t,b,m,s,img) in enumerate(data.pop('frames')):
            name=''
            if isinstance(img,str) and img.startswith('data:image/jpeg;base64,'):
                raw=base64.b64decode(img.split(',',1)[1],validate=True)
                if raw.startswith(bytes.fromhex('ffd8ff')):
                    name=f'frame_{i:06d}.jpg'
                    (dest/name).write_bytes(raw)
            rows.writerow([t,b,m,s,name])
    for key in ('traces','scans'):
        with (dest/(key+'.jsonl')).open('w',encoding='utf8') as f:
            for x in data.pop(key):f.write(json.dumps(x,ensure_ascii=False)+'\n')
    (dest/'context.json').write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf8')
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('src',type=Path);p.add_argument('dest',type=Path)
    args=p.parse_args()
    unpack(args.src,args.dest)
