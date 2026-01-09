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


colors = [
    ('red', (1.0, 0.0, 0.0)),
    ('green', (0.0, 1.0, 0.0)),
    ('blue', (0.0, 0.0, 1.0)),
    ('yellow', (1.0, 1.0, 0.0)),
    # ('olive', (0.5, 0.5, 0.0)),
    ('purple', (0.5, 0.0, 0.5)),
    # ('teal', (0, 0.5, 0.5)),
    # ('black', (0.0, 0.0, 0.0)),
    # ('white', (1.0, 1.0, 1.0)),
]

class BimanualPushBoxShape1(BimanualTask):

    def init_task(self) -> None:

        self.item = Shape('cube')
        self.targets = [Shape('target'), Shape('target1')]
        self.register_graspable_objects([self.item])

        self.waypoint_mapping = defaultdict(lambda: 'left')
        self.waypoint_mapping.update({'waypoint0': 'right', 'waypoint2': 'right'})


    def init_episode(self, index) -> List[str]:
        self._variation_index = index

        target_pos = self.targets[index].get_position()
        item_pos = self.item.get_position()
        if target_pos[1] - item_pos[1] < 0:
            Dummy('waypoint0').set_position(position=(-0.18121, 0.13718, 0.001), relative_to=self.item)
            Dummy('waypoint1').set_position(position=(-0.18121, -0.13718, 0.001), relative_to=self.item)
            Dummy('waypoint2').set_position(position=(0.18247, 0.13781, 0.001), relative_to=self.item)
            Dummy('waypoint3').set_position(position=(0.18521, -0.13781, 0.001), relative_to=self.item)

        # if self.targets[0].get_position()[1] < 0:
        #     way0Pos = Dummy('waypoint0').get_position()
        #     way1Pos = Dummy('waypoint1').get_position()
        #     way2Pos = Dummy('waypoint2').get_position()
        #     way3Pos = Dummy('waypoint3').get_position()
        #     Dummy('waypoint0').set_position(way1Pos)
        #     Dummy('waypoint1').set_position(way0Pos)
        #     Dummy('waypoint2').set_position(way3Pos)
        #     Dummy('waypoint3').set_position(way2Pos)



        #Dummy('waypoint0').set_position(position=(0,0,0),relative_to=self.target)
        #Dummy('waypoint0').set_position(position=(0,0,0),relative_to=self.target)
        if index == 0:
            success_sensor = ProximitySensor('success0')
            name = 'retangular'
        else:
            success_sensor = ProximitySensor('success1')
            name = 'circle'
        self.register_success_conditions([DetectedCondition(self.item, success_sensor)])
        return [f'push the box to the {name} area']

    def variation_count(self) -> int:
        return 2

    def base_rotation_bounds(self) -> Tuple[List[float], List[float]]:
        angle = np.deg2rad(90)
        return [0, 0, - angle], [0, 0, angle]
