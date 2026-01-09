from typing import List, Tuple
import numpy as np
from pyrep.objects.object import Object
from pyrep.objects.proximity_sensor import ProximitySensor
from pyrep.objects.shape import Shape
from rlbench.backend.conditions import DetectedCondition
from rlbench.backend.conditions import NothingGrasped
from rlbench.backend.task import BimanualTask
from collections import defaultdict
from rlbench.backend.spawn_boundary import SpawnBoundary
from pyrep.objects.dummy import Dummy

class BimanualPutBottleInFridgeSize(BimanualTask):

    def init_task(self) -> None:
        bottle = Shape('bottle')
        bottle0 = Shape('bottle0')
        self.register_graspable_objects([bottle, bottle0])
        
        
        self.waypoint_mapping = defaultdict(lambda: 'left')
        for i in range(4):
            self.waypoint_mapping[f'waypoint{i}'] = 'right'

        self.spawn_boundaries = [Shape('fridge_root')]

    def init_episode(self, index: int) -> List[str]:

        self._variation_index = index

        s = Shape('fridge_root')
        s.set_position([ 0.05, -0.275,  0.752])
        print(s.get_position())

        b = SpawnBoundary(self.spawn_boundaries)
        b.sample(Shape('bottle'), min_distance=0.1)
        b.sample(Shape('bottle0'), min_distance=0.1)

        if index == 1:
            name = 'bigest'
            Dummy('waypoint4').set_position(Dummy('anchor0').get_position())
            Dummy('waypoint5').set_position(Dummy('anchor1').get_position())
            Dummy('waypoint6').set_position(Dummy('anchor2').get_position())
            self.register_success_conditions(
            [DetectedCondition(Shape('bottle0'), ProximitySensor('success')),
             NothingGrasped(self.robot.right_gripper), NothingGrasped(self.robot.left_gripper)])
        else:
            name = 'smallest'
            self.register_success_conditions(
            [DetectedCondition(Shape('bottle'), ProximitySensor('success')),
             NothingGrasped(self.robot.right_gripper), NothingGrasped(self.robot.left_gripper)])

        return [f'put {name} bottle in fridge',
                f'place the {name} bottle inside the fridge',
                f'open the fridge and put the {name} bottle in there',
                f'open the fridge door, pick up the {name} bottle, and leave it in the fridge']

    def variation_count(self) -> int:
        return 2

    def boundary_root(self) -> Object:
        return Shape('fridge_root')

    def is_static_workspace(self):
        return True

    def base_rotation_bounds(self) -> Tuple[Tuple[float, float, float],
                                            Tuple[float, float, float]]:
        return (0.0, 0.0, -np.pi / 4), (0.0, 0.0, np.pi / 4)
