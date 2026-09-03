"""Read the mission's real defaults out of the launch file.

The workspace rule is that every setting has exactly one default and it
lives in ``defect_detection.launch.xml``. A simulator that kept its own
copy of the map resolution or the height band would drift from the robot
silently, and every number it produced would be about a configuration
nobody runs. So the launch file is parsed, not mirrored.
"""
from pathlib import Path
import xml.etree.ElementTree as ElementTree

LAUNCH = (
    Path(__file__).resolve().parents[2]
    / 'src' / 'defect_detection' / 'launch' / 'defect_detection.launch.xml'
)


def launch_defaults(path=None):
    """Every ``<arg name= default=>`` in the launch file, as strings."""
    tree = ElementTree.parse(path or LAUNCH)
    return {
        element.get('name'): element.get('default')
        for element in tree.getroot().iter('arg')
        if element.get('default') is not None
    }


class MissionParams:
    """The subset of the mission's settings the map and planner need."""

    def __init__(self, overrides=None):
        defaults = launch_defaults()
        defaults.update(overrides or {})
        self.raw = defaults

        self.map_resolution = self.number('map_resolution')
        self.map_padding = self.number('map_padding_m', 2.0)
        self.min_range = self.number('spot_depth_min_range_m')
        self.max_range = self.number('spot_depth_max_range_m')
        self.decimate = int(self.number('spot_depth_decimate'))
        self.free_ray_decimate = int(self.number('spot_depth_free_ray_decimate'))
        self.min_height = self.number('spot_depth_min_height_m')
        self.max_height = self.number('spot_depth_max_height_m')
        self.standing_height = self.number('spot_depth_standing_height_m')
        self.slope_tolerance = self.number('spot_depth_ground_slope_tolerance')
        self.depth_min_z = self.number('map_depth_min_z')
        self.depth_max_z = self.number('map_depth_max_z')

        self.exploration_radius = self.number('exploration_radius_m')
        self.min_frontier_distance = self.number('planner_min_frontier_distance_m')
        self.min_cluster_cells = int(self.number('planner_min_frontier_cluster_cells'))
        self.travel_decay = self.number('planner_travel_decay_m')
        self.max_goal_travel = self.number('exploration_max_goal_travel_m')
        # The frontier planner and the scan planner have separate copies of
        # this and they are allowed to differ. Read the planner's.
        self.travel_grid_resolution = self.number(
            'exploration_travel_grid_resolution_m')

    def number(self, name, fallback=None):
        value = self.raw.get(name)
        if value is None:
            if fallback is None:
                raise KeyError(f'{name} has no default in the launch file')
            return float(fallback)
        return float(value)
