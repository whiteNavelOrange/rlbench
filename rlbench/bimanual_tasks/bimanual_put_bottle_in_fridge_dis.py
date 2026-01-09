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

class BimanualPutBottleInFridgeDis(BimanualTask):

    def init_task(self) -> None:
        self.bottle = Shape('bottle')
        self.bottle0 = Shape('bottle0')
        self.register_graspable_objects([self.bottle, self.bottle0])
        
        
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
        b.sample(self.bottle, min_distance=0.1)
        b.sample(self.bottle0, min_distance=0.1)

        fridge_pos = Shape('fridge_base').get_position()
        bottle0_pos = self.bottle0.get_position()
        bottle_pos = self.bottle.get_position()
        if index == 0:
            name = 'far from'
            if self.get_dis(fridge_pos, bottle0_pos) > self.get_dis(fridge_pos, bottle_pos):
                target = self.bottle0
                Dummy('waypoint4').set_position(Dummy('anchor0').get_position())
                Dummy('waypoint5').set_position(Dummy('anchor1').get_position())
                Dummy('waypoint6').set_position(Dummy('anchor2').get_position())
            else:
                target = self.bottle
            

            
        else:
            name = 'near to'
            if self.get_dis(fridge_pos, bottle0_pos) < self.get_dis(fridge_pos, bottle_pos):
                target = self.bottle0
                Dummy('waypoint4').set_position(Dummy('anchor0').get_position())
                Dummy('waypoint5').set_position(Dummy('anchor1').get_position())
                Dummy('waypoint6').set_position(Dummy('anchor2').get_position())
            else:
                target = self.bottle


        self.register_success_conditions(
        [DetectedCondition(target, ProximitySensor('success')),
            NothingGrasped(self.robot.right_gripper), NothingGrasped(self.robot.left_gripper)])
        
        
        return [f'place the bottle that is {name} fridge inside the fridge',
            f'open the fridge and put the bottle that is {name} fridge in there',
            f'open the fridge door, pick up the bottle that is {name} fridge, and leave it in the fridge']
        

    def get_dis(self, x1, x2):
        return np.sum((x1 - x2) ** 2)

    def variation_count(self) -> int:
        return 2

    def boundary_root(self) -> Object:
        return Shape('fridge_root')

    def is_static_workspace(self):
        return True

    def base_rotation_bounds(self) -> Tuple[Tuple[float, float, float],
                                            Tuple[float, float, float]]:
        return (0.0, 0.0, -np.pi / 4), (0.0, 0.0, np.pi / 4)
