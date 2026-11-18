"""Keep Foxy service replies from overtaking request registration."""
import threading

from rclpy.callback_groups import CallbackGroup


class ServiceClientGroup(CallbackGroup):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.registration_lock = threading.Lock()

    def create_client(self, service, name):
        return self.node.create_client(service, name, callback_group=self)

    def can_execute(self, entity):
        return True

    def beginning_execution(self, entity):
        # In Foxy, call_async sends before it registers the pending future.
        # A response taken in that interval is silently discarded by the executor.
        return self.registration_lock.acquire(blocking=False)

    def ending_execution(self, entity):
        self.registration_lock.release()
