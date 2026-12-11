"""Check the Gazebo CLI edge case seen during end-to-end verification."""

import json
import unittest

from wipro_cell_bringup.check_cell import first_gazebo_message


class GazeboFeedbackTests(unittest.TestCase):
    def test_single_pose_read_tolerates_extra_stream_messages(self):
        first = {"pose": [{"name": "tea_box", "position": {"x": 0.64}}]}
        later = {"pose": [{"name": "tea_box", "position": {"x": 0.65}}]}
        for output in (json.dumps(first), "\n" + json.dumps(first) + "\n" + json.dumps(later)):
            with self.subTest(output=output):
                self.assertEqual(first_gazebo_message(output), first)

    def test_invalid_pose_output_is_reported(self):
        with self.assertRaises(json.JSONDecodeError):
            first_gazebo_message("invalid output")
