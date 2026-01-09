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
    ('olive', (0.5, 0.5, 0.0)),
    ('purple', (0.5, 0.0, 0.5)),
    ('teal', (0, 0.5, 0.5)),
    #('black', (0.0, 0.0, 0.0)),
    #('white', (1.0, 1.0, 1.0)),
]

class BimanualPutItemInDrawerSize(BimanualTask):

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

        color_choices = np.random.choice(list(range(len(colors))), size=1, replace=False)
        for item in self.items:
            item.set_color(colors[color_choices[0]][1])


    

        b = SpawnBoundary([self.boundaries])
        b.MAX_SAMPLES = 1000
        b.clear()
        for item in self.items:
            try:
                b.sample(item, min_distance=0.05)
            except BoundaryError as err:
                logging.warning("error %s. Sampling again while ignoring collisions ", err)
                b.sample(item, ignore_collisions=True, min_distance=0.05)

        option = self._options[index % 3]
        anchor = self._anchors[index % 3]
        self._waypoint1.set_position(anchor.get_position())
        success_sensor = ProximitySensor('success_' + option)
        
        
        if index // 3 == 0:
            name = 'biggest'
            self.register_success_conditions([DetectedCondition(self.items[0], success_sensor)])
        else:
            name = 'smallest'
            Dummy('waypoint3').set_position(position=(0, 0, -0.1), relative_to=self.items[1])
            Dummy('waypoint3').set_orientation(orientation=(np.pi, 0, -np.pi / 2), relative_to=self.items[1])
            self.register_success_conditions(
                        [DetectedCondition(self.items[1], success_sensor)])

        return [f'put the {name} item in the {option} drawer',
                f'put the {name} block away in the {option} drawer',
                f'open the {name} drawer and place the {name} block inside of it',
                f'leave the {name} block in the {option} drawer']

    def variation_count(self) -> int:
        return 3 * 2 # len(self._options)

    def base_rotation_bounds(self) -> Tuple[List[float], List[float]]:
        return [0, 0, - np.pi / 8], [0, 0, np.pi / 8]
