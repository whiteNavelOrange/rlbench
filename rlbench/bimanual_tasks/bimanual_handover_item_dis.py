from collections import defaultdict
from typing import List, Tuple

import numpy as np
from pyrep.objects.proximity_sensor import ProximitySensor
from pyrep.objects.shape import Shape
from rlbench.backend.conditions import DetectedCondition
from rlbench.backend.task import BimanualTask
from rlbench.backend.spawn_boundary import SpawnBoundary
from pyrep.objects.dummy import Dummy
from rlbench.backend.exceptions import BoundaryError
from absl import logging
from pyrep.objects.object import Object
from rlbench.backend.conditions import Condition


colors = [
    ('red', (1.0, 0.0, 0.0)),
    ('green', (0.0, 1.0, 0.0)),
    ('blue', (0.0, 0.0, 1.0)),
    ('yellow', (1.0, 1.0, 0.0)),
    #('olive', (0.5, 0.5, 0.0)),
    ('purple', (0.5, 0.0, 0.5)),
    #('teal', (0, 0.5, 0.5)),
    #('black', (0.0, 0.0, 0.0)),
    #('white', (1.0, 1.0, 1.0)),
]

class LiftedCondition(Condition):

    def __init__(self, item: Shape, min_height: float):
        self.item = item
        self.min_height = min_height

    def condition_met(self):
        pos = self.item.get_position()
        return pos[2] >= self.min_height, False

class BimanualHandoverItemDis(BimanualTask):

    def init_task(self) -> None:

        self.items = [Shape(f'item{i}') for i in range(5)]

        self.register_graspable_objects(self.items)

        self.waypoint_mapping = defaultdict(lambda: 'left')
        self.waypoint_mapping.update({'waypoint0': 'right', 'waypoint5': 'right'})

        self.boundaries = Shape('handover_item_boundary')
        self.boundary_init_pose = Shape('handover_item_boundary').get_position()


    def init_episode(self, index:  int) -> List[str]:

        self._variation_index = index

        color_choices = np.random.choice(list(range(len(colors))), size=5, replace=False)
        
        right_success_sensor = ProximitySensor('Panda_rightArm_gripper_attachProxSensor')
        left_success_sensor = ProximitySensor('Panda_leftArm_gripper_attachProxSensor')


        for item, i in zip(self.items, color_choices):
            item.set_color(colors[i][1])
        if index == 0:
            name1 = colors[1][0]
            name2 = colors[2][0]
            self.register_success_conditions(
            [DetectedCondition(self.items[0], right_success_sensor),  
             DetectedCondition(self.items[0], left_success_sensor, negated=True),
             LiftedCondition(self.items[0], 0.8)])
        elif index == 1:
            name1 = colors[0][0]
            name2 = colors[3][0]
            self.register_success_conditions(
            [DetectedCondition(self.items[1], right_success_sensor),  
             DetectedCondition(self.items[1], left_success_sensor, negated=True),
             LiftedCondition(self.items[1], 0.8)])
            Dummy('waypoint2').set_position(position=(0, 0, 0), relative_to=self.items[1])           
        else:
            name1 = colors[0][0]
            name2 = colors[4][0]
            self.register_success_conditions(
            [DetectedCondition(self.items[2], right_success_sensor),  
             DetectedCondition(self.items[2], left_success_sensor, negated=True),
             LiftedCondition(self.items[2], 0.8)])
            Dummy('waypoint2').set_position(position=(0, 0, 0), relative_to=self.items[2])           



        return [f'bring me the item between the {name1} item and the {name2} item',
                f'hand over the object between the {name2} object and the {name1} object']

    def variation_count(self) -> int:
        return 3
    
    #def boundary_root(self) -> Object:
    #    return Shape('handover_item_boundary')

    def is_static_workspace(self):
        return True

    def base_rotation_bounds(self) -> Tuple[List[float], List[float]]:
        return [0, 0, - np.pi / 8], [0, 0, np.pi / 8]
