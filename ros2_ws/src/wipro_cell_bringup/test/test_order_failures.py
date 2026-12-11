"""Check order sequencing and faults that are awkward to inject into Gazebo."""

from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from wipro_cell_bringup.grasp_scene import pose_at
from wipro_cell_bringup.motion import RobotClient
from wipro_cell_bringup.order_node import Order, OrderNode, ProductUnavailable


class OrderExecutionTests(unittest.TestCase):
    def test_multi_item_order_returns_home_after_all_placements(self):
        order = Order("multi-item", ("cereal_box", "tea_box", "juice_carton"))
        moves = []
        probe = SimpleNamespace(
            phase=Mock(),
            publish=Mock(),
            go_home=lambda: moves.append("home"),
            observe=Mock(return_value={name: pose_at([0.64, 0, 0.4]) for name in order.items}),
            scene=SimpleNamespace(refresh=Mock()),
            pick=lambda name, pose: moves.append(f"pick {name}"),
            place=lambda name, pose: moves.append(f"place {name}"),
        )

        OrderNode.run(probe, order)

        self.assertEqual(
            moves,
            [
                "home",
                "pick cereal_box",
                "place cereal_box",
                "pick tea_box",
                "place tea_box",
                "pick juice_carton",
                "place juice_carton",
                "home",
            ],
        )
        self.assertEqual(probe.publish.call_args.args, ("completed", order.order_id))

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

    def test_stream_loss_after_an_empty_frame_is_a_camera_fault(self):
        def expire(predicate, timeout, description):
            predicate()
            raise TimeoutError(description)

        probe = SimpleNamespace(
            get_clock=Mock(),
            fresh_frame=Mock(side_effect=[SimpleNamespace(detections=[]), None]),
            wait_until=expire,
        )

        with self.assertRaisesRegex(TimeoutError, "No fresh world-frame"):
            OrderNode.observe(probe, ["juice_carton"])
