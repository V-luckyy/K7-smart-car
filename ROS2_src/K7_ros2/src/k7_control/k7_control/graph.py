"""ROS graph discovery and standalone sampling of lightweight K7 topics."""
import time

def snapshot(node, car='', scoped=False):
    from rclpy.action import get_action_server_names_and_types_by_node
    result={}
    for name,ns in node.get_node_names_and_namespaces():
        full=ns.rstrip('/')+'/'+name
        if name.startswith(('_ros2cli','k7_inspector')): continue
        if scoped and ns.strip('/').split('/')[0] in ('car1','car2','car3') and ns.strip('/').split('/')[0]!=car: continue
        try:
            result[full]=dict(publishers=dict(node.get_publisher_names_and_types_by_node(name,ns)),
                              subscribers=dict(node.get_subscriber_names_and_types_by_node(name,ns)),
                              services=dict(node.get_service_names_and_types_by_node(name,ns)),
                              actions=dict(get_action_server_names_and_types_by_node(node,name,ns)))
        except RuntimeError: continue  # A node can exit during discovery.
    return dict(nodes=result,stamp=time.time())

if __name__=='__main__':
    import json,rclpy,sys
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Float32
    rclpy.init(args=[])
    n=rclpy.create_node('k7_inspector')
    try:
        prefix='/'+sys.argv[1]+'/' if len(sys.argv)>1 else '/'
        sample,seen={},{}
        def update(key,**fields):
            sample.update(fields)
            seen[key]=time.monotonic()
        def odom(m):
            p,t=m.pose.pose.position,m.twist.twist
            update('odom',x=p.x,y=p.y,v=t.linear.x,w=t.angular.z)
        def status(m,kind):
            if not m.status:return
            fields={v.key:v.value for v in m.status[0].values}
            if kind=='task':update(kind,task=fields.get('state'))
            else:update(kind,guard='HOLD' if fields.get('held')=='True' else fields.get('source'))
        for topic,typ,callback in [
            ('odom',Odometry,odom),
            ('cmd_vel',TwistStamped,lambda m:update('cmd',cmd=[m.twist.linear.x,m.twist.angular.z])),
            ('battery/voltage',Float32,lambda m:update('battery',battery=m.data)),
            ('task/status',DiagnosticArray,lambda m:status(m,'task')),
            ('control/status',DiagnosticArray,lambda m:status(m,'control'))]:
            n.create_subscription(typ,prefix+topic,callback,qos_profile_sensor_data)
        end=time.monotonic()+1.6
        while time.monotonic()<end: rclpy.spin_once(n,timeout_sec=.1)
        sample['ages']={k:time.monotonic()-v for k,v in seen.items()}
        print(json.dumps(dict(snapshot(n),sample=sample),allow_nan=False))
    finally:
        n.destroy_node();rclpy.shutdown()
