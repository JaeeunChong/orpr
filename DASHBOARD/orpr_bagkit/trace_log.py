"""Optional instrumentation. Use only inside a ROS 2 node, never as a drive interface."""
import json
import time

class Trace:
    def __init__(self,node):
        from std_msgs.msg import String
        from rclpy.qos import qos_profile_sensor_data
        self.msg=String
        self.pub=node.create_publisher(String,'/orpr/trace',qos_profile_sensor_data)
        self.node=node
        self.seq=0
        self.failures=0

    def log(self, **fields):
        # Supply real values from the algorithm. Absent values stay unknown.
        self.seq+=1
        try:
            fields={k:str(v) if k.endswith('_ns') and isinstance(v,int) else v for k,v in fields.items()}
            record=dict(fields,schema=1,seq=self.seq,log_ns=str(self.node.get_clock().now().nanoseconds),
                        mono_ns=str(time.monotonic_ns()),logger_errors=self.failures)
            self.pub.publish(self.msg(data=json.dumps(record,ensure_ascii=False,allow_nan=False)))
            return True
        except Exception:
            self.failures+=1
            if self.failures==1:
                self.node.get_logger().warning('Trace logging failed. Check value types and missing data.')
            return False
