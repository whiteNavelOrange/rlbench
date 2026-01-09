from collections import defaultdict
from typing import List, Tuple

import numpy as np
from pyrep.objects.dummy import Dummy
from pyrep.objects.joint import Joint
from pyrep.objects.proximity_sensor import ProximitySensor
from pyrep.objects.shape import Shape
from rlbench.backend.conditions import DetectedCondition
from rlbench.backend.task import Task
from rlbench.backend.task import BimanualTask
from rlbench.backend.spawn_boundary import SpawnBoundary
from rlbench.backend.exceptions import BoundaryError
from absl import logging

colors = [
    ('red', (1.0, 0.0, 0.0)),
    ('green', (0.0, 1.0, 0.0)),
    ('blue', (0.0, 0.0, 1.0)),
    ('yellow', (1.0, 1.0, 0.0)),
    #('olive', (0.5, 0.5, 0.0)),
    # ('purple', (0.5, 0.0, 0.5)),
    #('teal', (0, 0.5, 0.5)),
    #('black', (0.0, 0.0, 0.0)),
    #('white', (1.0, 1.0, 1.0)),
]

class BimanualPutItemInDrawerDis(BimanualTask):

    def init_task(self) -> None:
        self._options = ['bottom', 'middle', 'top']
        self._anchors = [Dummy('waypoint_anchor_%s' % opt)
                         for opt in self._options]
        self._joints = [Joint('drawer_joint_%s' % opt)
                        for opt in self._options]
        self._waypoint1 = Dummy('waypoint1')
        self.items = [Shape(f'item{i}') for i in range(3)]
        self.register_graspable_objects(self.items)

        self.waypoint_mapping = defaultdict(lambda: 'right')
        self.waypoint_mapping.update({'waypoint0': 'left', 'waypoint1': 'left', 'waypoint2': 'left'})
        self.boundaries = Shape('item_boundary')

    def init_episode(self, index) -> List[str]:
        self._variation_index = index

        color_choices = np.random.choice(list(range(len(colors))), size=3, replace=False)
        for item, i in zip(self.items, color_choices):
            item.set_color(colors[i][1])
        option = self._options[index % 3]
        anchor = self._anchors[index % 3]
        self._waypoint1.set_position(anchor.get_position())
        success_sensor = ProximitySensor('success_' + option)

        if index // 3 == 0:
            name = 'middle'
            self.register_success_conditions(
            [DetectedCondition(self.items[0], success_sensor)])
        elif index // 3 == 1:
            name = 'left'
            self.register_success_conditions(
            [DetectedCondition(self.items[1], success_sensor)])
            Dummy('waypoint3').set_position(position=(0, 0, 0), relative_to=self.items[1])           
        else:
            name = 'right'
            self.register_success_conditions(
            [DetectedCondition(self.items[2], success_sensor)])
            Dummy('waypoint3').set_position(position=(0, 0, 0), relative_to=self.items[2])           

        return [f'open the {option} drawer and place the {name} block inside of drawer']

    def variation_count(self) -> int:
        return 3 * 3 # len(self._options)

    def base_rotation_bounds(self) -> Tuple[List[float], List[float]]:
        return [0, 0, - np.pi / 8], [0, 0, np.pi / 8]
