"""Local metric SLAM and goal tracking. Origin is the starting axle center."""
import heapq
import math
import cv2
import numpy as np

N, SCALE = 241, 10
CENTER = N // 2


def cell(point):
    return tuple(map(int, np.rint(np.array(point)*SCALE + CENTER)))


def metric(point):
    return (np.array(point)-CENTER)/SCALE


def plan(grid, start, goal, margin):
    occupied = (grid >= 2).astype(np.uint8)
    blocked = cv2.dilate(occupied, cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE, (2*margin+1, 2*margin+1)))
    if not all(0 <= i < N for i in (*start, *goal)) or blocked[goal[1], goal[0]]:
        return []
    queue = [(0, 0, start)]
    cost, parent = {start: 0}, {}
    while queue:
        _, g, node = heapq.heappop(queue)
        if g != cost[node]:
            continue
        if node == goal:
            path = [node]
            while node in parent:
                node = parent[node]
                path.append(node)
            return path[::-1]
        x, y = node
        for dx, dy in ((1,0), (-1,0), (0,1), (0,-1), (1,1), (1,-1), (-1,1), (-1,-1)):
            a, b = x+dx, y+dy
            if not (0 <= a < N and 0 <= b < N) or blocked[b, a]:
                continue
            if dx and dy and (blocked[y, a] or blocked[b, x]):
                continue
            new = g + math.hypot(dx, dy) + (1 if grid[b, a] == 0 else 0)
            if new < cost.get((a, b), math.inf):
                cost[a, b], parent[a, b] = new, node
                heapq.heappush(queue, (new+math.dist((a,b), goal), new, (a,b)))
    return []


class Navigator:
    def __init__(self, clearance=.6):
        self.grid = np.zeros((N, N), np.int16)
        self.xy = np.zeros(2)
        self.yaw = 0.
        self.goal = None
        self.path = []
        self.status = 'Idle'
        self.margin = math.ceil(clearance*SCALE)

    def target(self, point):
        self.goal = None if point is None else np.asarray(point, float)
        self.path = []
        self.status = 'Idle' if point is None else 'Planning'

    def predict(self, travel, rotation):
        mid = self.yaw + rotation/2
        self.xy += travel*np.array([math.cos(mid), math.sin(mid)])
        self.yaw += rotation

    def observe(self, angles, ranges, limit):
        valid = np.isfinite(ranges) & (ranges > .05)
        d = np.minimum(ranges[valid], limit)
        bearing = angles[valid] + self.yaw
        hits = d < limit
        # Correlate nearby pose hypotheses against previously occupied cells.
        if hits.sum() >= 12 and self.grid.max() >= 2:
            field = cv2.distanceTransform((self.grid < 2).astype(np.uint8), cv2.DIST_L2, 3)
            dx, dy, da = np.mgrid[-1:2, -1:2, -2:3].reshape(3, -1, 1)
            theta = bearing[hits] + da*.012
            x = np.rint(CENTER + SCALE*(self.xy[0]+d[hits]*np.cos(theta))+dx).astype(int)
            y = np.rint(CENTER + SCALE*(self.xy[1]+d[hits]*np.sin(theta))+dy).astype(int)
            error = np.minimum(field[y.clip(0,N-1), x.clip(0,N-1)], 3).mean(axis=1)
            i = np.argmin(error + (.16*(dx*dx+dy*dy)+.045*da*da).ravel())
            self.xy += np.array([dx[i,0], dy[i,0]])/SCALE
            self.yaw += da[i,0]*.012
            bearing += da[i,0]*.012
        ends = np.rint(CENTER + SCALE*(self.xy + np.column_stack(
            (d*np.cos(bearing), d*np.sin(bearing))))).astype(np.int32)
        free = np.zeros_like(self.grid)
        start = cell(self.xy)
        for end in ends:
            cv2.line(free, start, tuple(end), 1)
        self.grid -= free
        x, y = ends[hits].T
        inside = (x>=0)&(x<N)&(y>=0)&(y<N)
        self.grid[y[inside], x[inside]] += 6
        self.grid.clip(-4, 12, out=self.grid)
        if self.goal is not None:
            self.path = plan(self.grid, start, cell(self.goal), self.margin)

    def command(self, angles, ranges):
        if self.goal is None:
            return 0., 0.
        distance = np.linalg.norm(self.goal-self.xy)
        if distance < .2:
            self.target(None)
            self.status = 'Arrived'
            return 0., 0.
        if not self.path:
            self.status = 'No route'
            return 0., 0.
        dx, dy = metric(self.path[min(4,len(self.path)-1)]) - self.xy
        error = math.remainder(math.atan2(dy, dx)-self.yaw, math.tau)
        yaw = max(-1.3, min(1.3, 2.4*error))
        forward = ranges*np.cos(angles)
        lane = (forward>0) & (abs(ranges*np.sin(angles)) < .45)
        gap = forward[lane].min(initial=0. if not lane.any() else 10.)
        v = min(.65, distance, max(0., gap-.5)) if abs(error)<.45 else 0.
        self.status = 'Tracking' if v or abs(yaw)>.1 else 'Blocked'
        return v, yaw
