from collections import defaultdict
from typing import List, Tuple

import numpy as np
from pyrep.objects.dummy import Dummy
from pyrep.objects.joint import Joint
from pyrep.objects.proximity_sensor import ProximitySensor
from pyrep.objects.shape import Shape
from pyrep.objects.object import Object
from rlbench.backend.conditions import DetectedCondition
from rlbench.backend.task import Task
from rlbench.backend.task import BimanualTask
from rlbench.backend.conditions import DetectedCondition
from rlbench.backend.conditions import Condition
from pyrep.objects.proximity_sensor import ProximitySensor
from rlbench.backend.spawn_boundary import SpawnBoundary

class LiftedCondition(Condition):

    def __init__(self, item: Shape, min_height: float):
        self.item = item
        self.min_height = min_height

    def condition_met(self):
        pos = self.item.get_position()
        return pos[2] >= self.min_height, False


class BimanualLiftTraySize3(BimanualTask):

    def init_task(self) -> None:
        self.item = Shape('item')
        self.tray = Shape('tray')
        self.item0 = Shape('item0')
        self.tray0 = Shape('tray0')


        self.register_graspable_objects([self.item])
        self.register_graspable_objects([self.item0])

        self.waypoint_mapping = defaultdict(lambda: 'left')
        for i in range(0, 7, 2):
            self.waypoint_mapping.update({f'waypoint{i}': 'right'})

    def init_episode(self, index) -> List[str]:


        self._variation_index = index

        right_sensor = ProximitySensor('Panda_rightArm_gripper_attachProxSensor')
        left_sensor = ProximitySensor('Panda_leftArm_gripper_attachProxSensor')

        #tray_visual = Shape('tray_visual')
        #print(self.item.get_position())
        #tray_visual.sample(self.item, min_distance=0.1, ignore_collisions=True)
        self.item.set_position([0.0, 0.0, 0.001], relative_to=self.tray, reset_dynamics=False)
        self.item0.set_position([0.0, 0.0, 0.001], relative_to=self.tray0, reset_dynamics=False)
        #print(self.item.get_position())

        


        if index ==0:
            name = 'big'
            self.register_success_conditions([
                LiftedCondition(self.tray, 1.2),
                LiftedCondition(self.item, 1.2),
                DetectedCondition(self.tray, right_sensor),
                DetectedCondition(self.tray, left_sensor)])
    
        else:
            name = 'small'
            self.register_success_conditions([
                LiftedCondition(self.tray0, 1.2),
                LiftedCondition(self.item0, 1.2),
                DetectedCondition(self.tray0, right_sensor),
                DetectedCondition(self.tray0, left_sensor)])
            
            Dummy('waypoint0').set_position(position=(0, -0.18, 0), relative_to=self.tray0)
            Dummy('waypoint1').set_position(position=(0, 0.18, 0), relative_to=self.tray0)
            Dummy('waypoint2').set_position(position=(0, -0.101, 0), relative_to=self.tray0)
            Dummy('waypoint3').set_position(position=(0, 0.101, 0), relative_to=self.tray0)
            Dummy('waypoint4').set_position(position=(0, -0.101, 0.38), relative_to=self.tray0)
            Dummy('waypoint5').set_position(position=(0, 0.101, 0.38), relative_to=self.tray0)
            # Dummy('waypoint0').set_orientation(orientation=(-np.pi / 2, 0, -np.pi), relative_to=self.tray0)
            # Dummy('waypoint1').set_orientation(orientation=(np.pi / 2, 0, 0), relative_to=self.tray0)
            # Dummy('waypoint2').set_orientation(orientation=(-np.pi / 2, 0, -np.pi), relative_to=self.tray0)
            # Dummy('waypoint3').set_orientation(orientation=(np.pi / 2, 0, 0), relative_to=self.tray0)
            # Dummy('waypoint4').set_orientation(orientation=(-np.pi / 2, 0, -np.pi), relative_to=self.tray0)
            # Dummy('waypoint5').set_orientation(orientation=(np.pi / 2, 0, 0), relative_to=self.tray0)
            
 

        return [f'Lift the {name} tray']

    def variation_count(self) -> int:
        return 2 #len(self._options)

    def boundary_root(self) -> Object:
        return Dummy('bimanual_lift_tray_size3')

    def base_rotation_bounds(self) -> Tuple[List[float], List[float]]:
        return [0, 0, - np.pi / 4], [0, 0, np.pi / 4]
