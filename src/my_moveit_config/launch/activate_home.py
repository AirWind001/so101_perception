"""Request activation only after the manager has loaded the component."""
import sys
import time
import rclpy
from controller_manager_msgs.srv import ListHardwareComponents, SetHardwareComponentState
from lifecycle_msgs.msg import State

def main():
    node = rclpy.create_node("activate_so101_home")
    def call(service, name, request):
        client = node.create_client(service, '/controller_manager/' + name)
        if not client.wait_for_service(timeout_sec=15):
            raise RuntimeError("Controller manager did not start")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=15)
        if not future.done():
            raise RuntimeError('Controller manager timeout')
        return future.result()
    until = time.monotonic() + 20
    while time.monotonic() < until:
        response = call(ListHardwareComponents, 'list_hardware_components', ListHardwareComponents.Request())
        if any(c.name == "SO101Home" and c.state.id == State.PRIMARY_STATE_UNCONFIGURED
               for c in response.component):
            break
        time.sleep(.15)
    else:
        raise RuntimeError('Expected unconfigured SO101Home')
    request = SetHardwareComponentState.Request(name="SO101Home",
        target_state=State(id=State.PRIMARY_STATE_ACTIVE, label="active"))
    result = call(SetHardwareComponentState, 'set_hardware_component_state', request)
    if not result.ok or result.state.id != State.PRIMARY_STATE_ACTIVE:
        print('Activation rejected. Controllers will not start.', flush=True)
        return 2
    print('Home preflight passed. Motors still passive.', flush=True)
    return 0

if __name__ == '__main__':
    rclpy.init()
    try:
        sys.exit(main())
    finally:
        rclpy.try_shutdown()
