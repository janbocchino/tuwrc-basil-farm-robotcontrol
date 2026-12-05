"""Explicit plant-task CLI; default mode only plans observation travel."""
import argparse
import json
import threading
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.action import ActionClient
from tuwrc_interfaces.action import HarvestPlant


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('station_id')
    parser.add_argument('--mode', choices=['plan', 'mock', 'hardware'], default='plan')
    parser.add_argument('--retreat', action='store_true')
    args = parser.parse_args(argv)
    rclpy.init(); node = Node('harvest_plant_client'); executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node); threading.Thread(target=executor.spin, daemon=True).start()
    client = ActionClient(node, HarvestPlant, '/harvest_plant'); handle = None; pending = None
    def wait(future, timeout):
        limit = time.monotonic()+timeout
        while not future.done() and time.monotonic() < limit and rclpy.ok(): time.sleep(.025)
        if not future.done(): raise TimeoutError('Harvest action timed out')
        return future.result()
    try:
        if not client.wait_for_server(timeout_sec=10): raise RuntimeError('Start harvest workflow first')
        pending = client.send_goal_async(HarvestPlant.Goal(station_id=args.station_id,
            mode=args.mode, retreat=args.retreat), feedback_callback=lambda f: print(
                f'{f.feedback.stage} (view {f.feedback.view_index+1})', flush=True))
        handle = wait(pending, 10)
        if not handle.accepted: raise RuntimeError('Harvest request rejected')
        result = wait(handle.get_result_async(), 600).result
        print(json.dumps(dict(success=result.success, outcome=result.outcome, message=result.message,
                              scan_id=result.scan_id, grasp_verified=result.grasp_verified,
                              verification_evidence=result.verification_evidence)))
        return 0 if result.success else 1
    except (KeyboardInterrupt, RuntimeError, TimeoutError) as exc:
        if handle and handle.accepted:
            try: wait(handle.cancel_goal_async(), 5); wait(handle.get_result_async(), 10)
            except Exception: pass
        elif pending:
            pending.add_done_callback(lambda f: f.result().cancel_goal_async() if f.result() and f.result().accepted else None)
            try: wait(pending, 5)
            except Exception: pass
        print(str(exc)); return 1
    finally:
        executor.shutdown(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
