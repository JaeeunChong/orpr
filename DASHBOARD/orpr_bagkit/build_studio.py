"""Package the same field panel for disconnected use without an HTTP server."""
import json
from pathlib import Path


def build(root):
    panel = (root/'panel.html').read_text(encoding='utf8')
    pages = {key: (root/(key+'.html')).read_text(encoding='utf8')
             for key in ('viewer', 'debug')}
    embedded = json.dumps(pages, ensure_ascii=False).replace('<', r'\u003c')
    marker = 'window.portableStudio=null;'
    assert panel.count(marker) == 1
    (root/'HY-RIDER_Studio.html').write_text(
        panel.replace(marker, 'window.portableStudio='+embedded+';'), encoding='utf8')


if __name__ == '__main__':
    build(Path(__file__).resolve().parent)
