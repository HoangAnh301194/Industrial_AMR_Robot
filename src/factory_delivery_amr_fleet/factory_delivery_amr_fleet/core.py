"""Pure Python FIFO task queue and conservative global traffic reservation."""
from dataclasses import dataclass
from math import hypot, isfinite

@dataclass(frozen=True)
class Task:
    id: str
    goals: tuple

def parse_task(data):
    if not isinstance(data, dict) or not isinstance(data.get("id"), str) or not data["id"].strip():
        raise ValueError("id must be a nonempty string")
    raw = data.get("goals")
    if not isinstance(raw, list) or not raw:
        raise ValueError("goals must be a nonempty list of [x,y,yaw_rad]")
    goals = []
    for g in raw:
        if not isinstance(g, list) or len(g) != 3 or any(type(v) not in (int,float) or not isfinite(v) for v in g):
            raise ValueError("invalid goal")
        goals.append(tuple(g))
    return Task(data["id"], tuple(goals))

class Fleet:
    def __init__(self, robots):
        self.robots = tuple(robots)
        if not self.robots or len(set(self.robots)) != len(self.robots):
            raise ValueError("invalid robot list")
        self.queue = []
        self.seen = set()
        self.active = None
        self.index = 0
        self.completed = []
        self.failed = []
        self.blocked = False

    def submit(self, task):
        if task.id in self.seen:
            raise ValueError("duplicate task id")
        self.seen.add(task.id)
        self.queue.append(task)

    def dispatch(self, poses):
        # Require all fleet poses; one active robot at a time.
        if self.active or self.blocked or not self.queue or any(r not in poses for r in self.robots):
            return None
        task = self.queue.pop(0)
        x,y,_ = task.goals[0]
        robot = min(self.robots, key=lambda r: (hypot(poses[r][0]-x, poses[r][1]-y), r))
        self.active = (robot, task)
        self.index = 0
        return robot, task.goals[0]

    def finish_goal(self, success):
        if not self.active:
            raise RuntimeError("no active task")
        robot, task = self.active
        if not success:
            self.failed.append(task.id)
            self.blocked = True
            # Keep reservation until operator verifies the robot is stopped.
            return None
        self.index += 1
        if self.index < len(task.goals):
            return robot, task.goals[self.index]
        self.completed.append(task.id)
        self.active = None
        return None
