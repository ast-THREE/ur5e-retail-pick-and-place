"""Regression checks for order failures that are awkward to inject into Gazebo."""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from wipro_cell_bringup.grasp_scene import pose_at
from wipro_cell_bringup.motion import RobotClient
from wipro_cell_bringup.order_node import Order, OrderNode, ProductUnavailable


class ExecutionFaults(unittest.TestCase):
    def test_lookup_error_after_grasp_latches_fault(self):
        order = Order("test-order", ("juice_carton",))
        probe = SimpleNamespace(
            stage="suction_on",
            phase=Mock(),
            publish=Mock(),
            go_home=Mock(),
            observe=Mock(return_value={"juice_carton": pose_at([0.64, 0, 0.77])}),
            scene=SimpleNamespace(refresh=Mock()),
            suction=SimpleNamespace(held="juice_carton"),
            pick=Mock(side_effect=KeyError("injected after suction")),
            ready_pub=Mock(),
            faulted=False,
        )

        OrderNode.run(probe, order)

        self.assertTrue(probe.faulted)
        self.assertFalse(probe.ready_pub.publish.call_args.args[0].data)
        self.assertEqual(probe.publish.call_args.args, ("failed", order.order_id))
        self.assertEqual(probe.publish.call_args.kwargs["held"], "juice_carton")

    def test_missing_stream_and_missing_stock_have_distinct_errors(self):
        def expire(predicate, timeout, description):
            if not predicate():
                raise TimeoutError(description)

        probe = SimpleNamespace(
            get_clock=Mock(),
            fresh_frame=Mock(return_value=None),
            wait_until=expire,
        )
        with self.assertRaisesRegex(TimeoutError, "No fresh world-frame"):
            OrderNode.observe(probe, ["juice_carton"])

        probe.fresh_frame.return_value = SimpleNamespace(detections=[])
        with self.assertRaisesRegex(ProductUnavailable, "juice_carton"):
            OrderNode.observe(probe, ["juice_carton"])

    def test_late_accepted_goal_receives_cancellation_request(self):
        client = SimpleNamespace(get_logger=Mock())
        handle = Mock(accepted=True)
        future = Mock()
        future.result.return_value = handle

        RobotClient.cancel_late_goal(client, future)

        handle.cancel_goal_async.assert_called_once_with()
