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


colors = [
    ('red', (1.0, 0.0, 0.0)),
    ('green', (0.0, 1.0, 0.0)),
    ('blue', (0.0, 0.0, 1.0)),
    ('yellow', (1.0, 1.0, 0.0)),
    ('olive', (0.5, 0.5, 0.0)),
    ('purple', (0.5, 0.0, 0.5)),
    ('teal', (0, 0.5, 0.5)),
    # ('black', (0.0, 0.0, 0.0)),
    ('white', (1.0, 1.0, 1.0)),
]

class LiftedCondition(Condition):

    def __init__(self, item: Shape, min_height: float):
        self.item = item
        self.min_height = min_height

    def condition_met(self):
        pos = self.item.get_position()
        return pos[2] >= self.min_height, False


class BimanualLiftBallSmall(BimanualTask):

    def init_task(self) -> None:
        self.ball = Shape('ball')
        self.oball = Shape('oball')
        #self.register_graspable_objects([self.tray])
        self.boundaries = Shape('boundary')
        self.waypoint_mapping = defaultdict(lambda: 'left')
        for i in range(0, 7, 2):
            self.waypoint_mapping.update({f'waypoint{i}': 'right'})

    def init_episode(self, index) -> List[str]:
        self._variation_index = index

        # color_name, color = colors[index]
        self.ball.set_color(colors[7][1])
        # color_choices = np.random.choice(list(      range(index)) + list(range(index + 1, len(colors))), size=1)

        self.oball.set_color(colors[7][1])
        b = SpawnBoundary([self.boundaries])
        b.MAX_SAMPLES = 1000
        b.clear()
        b.sample(self.ball)
        for ball in [self.ball, self.oball]:
            b.sample(ball, min_distance=0, min_rotation=(0, 0, 0), max_rotation=(0, 0, 0))

        self.register_success_conditions([LiftedCondition(self.ball, 0.95)])

        return [f'Lift the small ball']

    def variation_count(self) -> int:
        return 1 #len(self._options)

    def base_rotation_bounds(self) -> Tuple[List[float], List[float]]:
        return [0, 0, - np.pi / 8], [0, 0, np.pi / 8]
