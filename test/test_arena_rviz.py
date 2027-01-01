#!/usr/bin/env python3
"""Issues 19 and 14: arena.rviz offers no tools that move the robot, the goal or reset
the episode, and uses the namespaced manual-mode topics."""

import os
import unittest

import yaml

RVIZ = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "rviz", "arena.rviz")


class ArenaRvizTest(unittest.TestCase):

    def setUp(self):
        with open(RVIZ) as f:
            self.config = yaml.safe_load(f)["Visualization Manager"]

    def tools(self):
        return [tool["Class"] for tool in self.config["Tools"]]

    def test_no_tools_that_change_the_episode(self):
        for dangerous in ("rviz/SetInitialPose", "rviz/SetGoal", "rviz/PublishPoint"):
            self.assertNotIn(dangerous, self.tools())

    def test_kept_tools(self):
        self.assertEqual(self.tools(), [
            "rviz/Interact", "rviz/MoveCamera", "rviz/Select", "rviz/FocusCamera",
            "rviz/Measure", "rviz_plugins/ContinuousGapSelectionTool",
        ])

    def test_gap_selection_tool_prefix(self):
        tool = [t for t in self.config["Tools"] if t["Class"] == "rviz_plugins/ContinuousGapSelectionTool"][0]
        self.assertEqual(tool["Topic Prefix"], "/rto/")

    def displays(self, items=None, shown=True):
        """(display, shown) of every display; one is shown if it and the groups around it are enabled."""
        for item in self.config["Displays"] if items is None else items:
            on = shown and item.get("Enabled", True)
            yield item, on
            yield from self.displays(item.get("Displays", []), on)

    def test_no_unfiltered_pedestrians_shown(self):
        """/viz_visible_peds_only filters /rto/pedestrian_histories; pedsim's own displays show everybody."""
        everybody = ("/pedsim_visualizer/tracked_persons", "/pedsim_visualizer/tracked_groups",
                     "/pedsim_visualizer/forces", "/pedsim_visualizer/waypoints")
        for display, on in self.displays():
            if display.get("Topic", display.get("Marker Topic")) in everybody:
                self.assertFalse(on, display["Name"])

    def test_candidate_markers_topic(self):
        topics = [d.get("Marker Topic") for d, _ in self.displays() if d.get("Class") == "rviz/MarkerArray"]
        self.assertIn("/rto/manual_candidate_markers", topics)
        self.assertNotIn("/manual_candidate_markers", topics)


if __name__ == "__main__":
    unittest.main()
