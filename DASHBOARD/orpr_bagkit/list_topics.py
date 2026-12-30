from pathlib import Path
import sys,json
from rosbags.rosbag2 import Reader
with Reader(Path(sys.argv[1])) as r:
    print(json.dumps({c.topic:c.msgtype for c in r.connections}))
