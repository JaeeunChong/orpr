"""Read-only, low-rate optional watcher. No hardware commands."""
import sys,time,json,base64,math
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.node import Node
from sensor_msgs.msg import Image,CompressedImage,LaserScan
from std_msgs.msg import String
from rcl_interfaces.msg import Log
from collections import deque
from finals import motor_message, parse_status
from sensor_status import battery_state, diagnostic_state
from rosidl_runtime_py.utilities import get_message
try:
    import cv2,numpy as np
except ImportError:
    cv2=None
def main():
    cfg=json.loads(sys.argv[1])
    front=math.radians(float(sys.argv[2]) if len(sys.argv)>2 else 0)
    rclpy.init(args=[])
    node=Node('orpr_preview')
    times={}; counts={}; rates={}
    logs=deque(maxlen=40)
    def cb(role,msg):
        t=time.monotonic()
        if role=='rosout':
            if msg.level<20:return
            logs.append([int(msg.level),msg.name[:120],msg.msg[:400]])
        counts[role]=counts.get(role,0)+1
        start=times.get(role)
        if start and t-start>=.25:
            rates[role]=round(counts[role]/(t-start),1)
        if t-times.get(role,-100)<.25:return
        times[role]=t
        counts[role]=0
        o={'role':role,'hz':rates.get(role)}
        if hasattr(msg,'header'):
            stamp=msg.header.stamp
            o['header_ns']=str(stamp.sec*10**9+stamp.nanosec)
        try:
            if role=='battery':o['power']=battery_state(msg)
            elif role=='diagnostics' and hasattr(msg,'status'):o['diagnoses']=diagnostic_state(msg)
            elif role=='rosout':o['logs']=list(logs)
            elif role=='camera':
                if cv2 is None:
                    raise ValueError('미리보기용 cv2/numpy 미설치')
                a=np.frombuffer(msg.data,dtype=np.uint8)
                if isinstance(msg,CompressedImage):
                    img=cv2.imdecode(a,cv2.IMREAD_COLOR)
                else:
                    enc=msg.encoding.lower()
                    ch={'bgr8':3,'rgb8':3,'mono8':1,'bgra8':4,'rgba8':4}[enc]
                    img=a.reshape(msg.height,msg.step)[:,:msg.width*ch].reshape(msg.height,msg.width,ch)[:,:,:3]
                    if enc.startswith('rgb'):img=img[:,:,::-1]
                h,w=img.shape[:2]
                small=cv2.resize(img,(400,max(1,int(400*h/w))))
                o['img']='data:image/jpeg;base64,'+base64.b64encode(cv2.imencode('.jpg',small,[cv2.IMWRITE_JPEG_QUALITY,70])[1]).decode()
            elif role=='scan':
                pts=[]
                for j,r in enumerate(msg.ranges):
                    if math.isfinite(r) and r>0 and msg.range_min<=r<=min(4,msg.range_max):
                        angle=msg.angle_min+j*msg.angle_increment-front
                        pts.extend([round(-r*math.sin(angle),3),round(r*math.cos(angle),3)])
                o['points']=pts
                o['state']=f'{len(pts)//2}점 · 4 m 이내'
            elif role=='finals_status':
                o.update(parse_status(msg.data))
            elif role=='cmd_requested' and hasattr(msg,'data'):
                o.update(motor_message(msg.data))
            elif role=='trace':
                v=json.loads(msg.data)
                for key in ('state','lap','mission','reason','seq','steer_sent','speed_sent','latency_ms','battery','battery_pct','source_ns','lane_confidence','send_ok','cpu_pct','gpu_pct','temperature_c','ram_pct'):
                    if v.get(key) is not None:o[key]=str(v[key])[:180]
                for key in ('boxes','lanes','target_x','target_y'):
                    if key in v and len(str(v[key]))<5000:o[key]=v[key]
        except Exception as ex:
            o['error']=str(ex)[:100]
        print(json.dumps(o),flush=True)
    channels={}
    def report():
        for item in channels.values():
            try:item['publishers']=node.count_publishers(item['topic'])
            except Exception:item['publishers']=None
        print(json.dumps(dict(role='_graph',channels=channels)),flush=True)
    for role,(name,typ) in cfg.items():
        channels[role]=dict(topic=name,type=typ)
        try:
            cls=get_message(typ)
            raw=role not in ('finals_status','camera','scan','trace','battery','diagnostics','rosout')
            if role=='cmd_requested' and typ=='std_msgs/msg/Int16MultiArray':raw=False
            node.create_subscription(cls,name,lambda msg,k=role:cb(k,msg),qos_profile_sensor_data,raw=raw)
        except Exception as exc:
            channels[role]['error']=str(exc)[:180]
    report()
    node.create_timer(1.0,report)
    rclpy.spin(node)
if __name__=='__main__':main()
