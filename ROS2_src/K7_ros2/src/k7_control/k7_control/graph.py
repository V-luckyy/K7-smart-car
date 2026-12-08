"""Read graph metadata in the calling node's DDS domain, without subscribing to payloads."""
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
    import json,rclpy
    rclpy.init()
    n=rclpy.create_node('k7_inspector')
    try:
        end=time.monotonic()+1.2
        while time.monotonic()<end: rclpy.spin_once(n,timeout_sec=.1)
        print(json.dumps(snapshot(n)))
    finally:
        n.destroy_node();rclpy.shutdown()
