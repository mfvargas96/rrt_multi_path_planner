"""
Intent-Aware RRT — solo desplazamiento lineal, sin componente rotacional.

Correcciones V8c:
  - Cuando Run() NO encuentra camino, path queda VACÍO (no línea recta)
  - Collision check reducido a 10 puntos para velocidad
"""

import numpy as np
from scipy.spatial import distance


class RrtPlanner:
    
    def __init__(self, treesMax, seedsPerAxis, mode='extVector'):
        self.treesMax = treesMax
        self.seedsPerAxis = seedsPerAxis
        self.mode = mode
        
        self.stepSize = 0.3
        self.goalBias = 0.10
        self.maxIterations = 2000
        
        self.intention_bias = 0.75
        self.intention_horizon = 5.0
        self.intention_spread = 0.4
        self.spread_compression = 0.7
        
        self.v_user = None
        self.v_user_magnitude = 0.0
        
        self.startPoint = None
        self.goalPoint = None
        self.limits = None
        self.obstacles = None
        self.obstaclesProcessed = []
        
        self.tree = []
        self.path = None
        self.smoothedPath = None
        
    def SetStartPoint(self, startPoint):
        self.startPoint = np.array(startPoint)
        
    def SetGoal(self, goalPoint):
        self.goalPoint = np.array(goalPoint)
        
    def SetLim(self, limits):
        self.limits = limits
        
    def SetObstacle(self, obstacles):
        self.obstacles = obstacles

    def SetIntention(self, v_user, magnitude=0.0):
        self.v_user = v_user
        self.v_user_magnitude = np.clip(magnitude, 0.0, 1.0)
        
    def GenerateObstacles(self):
        if self.obstacles is None:
            self.obstaclesProcessed = []
            return
        self.obstaclesProcessed = []
        if self.obstacles.ndim == 3:
            for i in range(self.obstacles.shape[2]):
                vertices = self.obstacles[:, :, i]
                if vertices.shape[0] > 0:
                    self.obstaclesProcessed.append(vertices)
        else:
            if self.obstacles.shape[0] > 0:
                self.obstaclesProcessed.append(self.obstacles)
    
    def Run(self):
        if self.startPoint is None or self.goalPoint is None:
            raise ValueError("Debe establecer punto de inicio y objetivo")
        
        self.tree = [(self.startPoint.copy(), -1)]
        goal_reached = False
        iterations = 0
        
        while iterations < self.maxIterations and not goal_reached:
            random_point = self._sampleWithIntention()
            
            nearest_idx = self._findNearestNode(random_point)
            nearest_point = self.tree[nearest_idx][0]
            new_point = self._steer(nearest_point, random_point)
            
            if self._isCollisionFree(nearest_point, new_point):
                self.tree.append((new_point, nearest_idx))
                dist_to_goal = np.linalg.norm(new_point - self.goalPoint)
                if dist_to_goal < self.stepSize:
                    goal_reached = True
                    self.tree.append((self.goalPoint.copy(), len(self.tree) - 1))
            
            iterations += 1
        
        if goal_reached:
            self._extractPath()
            self._smoothPath()
        else:
            # ===== FIX: NO crear línea recta que ignore obstáculos =====
            self.path = np.array([])
            self.smoothedPath = np.array([])
        
        return goal_reached

    def _sampleWithIntention(self):
        r = np.random.random()

        if r < self.goalBias:
            return self.goalPoint.copy()

        if self.v_user is not None and self.v_user_magnitude > 0.0:
            eff_bias = self.intention_bias * self.v_user_magnitude
            threshold = self.goalBias + eff_bias
            if r < threshold:
                return self._sampleIntentionCone()

        return self._generateRandomPoint()

    def _sampleIntentionCone(self):
        d = np.random.uniform(0.0, self.intention_horizon)
        p_base = self.startPoint + self.v_user * d
        
        perp1, perp2 = self._perpendicular_pair(self.v_user)
        
        sigma_eff = self.intention_spread * \
            (1.0 - self.spread_compression * self.v_user_magnitude)
        
        noise1 = np.random.normal(0.0, sigma_eff)
        noise2 = np.random.normal(0.0, sigma_eff)
        
        p_sample = p_base + perp1 * noise1 + perp2 * noise2
        
        if self.limits is not None:
            for ax in range(3):
                p_sample[ax] = np.clip(p_sample[ax],
                                       self.limits[ax, 0],
                                       self.limits[ax, 1])
        return p_sample

    @staticmethod
    def _perpendicular_pair(v):
        if abs(v[0]) < 0.9:
            ref = np.array([1.0, 0.0, 0.0])
        else:
            ref = np.array([0.0, 1.0, 0.0])
        perp1 = np.cross(v, ref)
        perp1 /= np.linalg.norm(perp1)
        perp2 = np.cross(v, perp1)
        perp2 /= np.linalg.norm(perp2)
        return perp1, perp2

    def _generateRandomPoint(self):
        if self.limits is None:
            return np.random.rand(3) * 5
        x = np.random.uniform(self.limits[0, 0], self.limits[0, 1])
        y = np.random.uniform(self.limits[1, 0], self.limits[1, 1])
        z = np.random.uniform(self.limits[2, 0], self.limits[2, 1])
        return np.array([x, y, z])
    
    def _findNearestNode(self, point):
        min_dist = float('inf')
        nearest_idx = 0
        for i, (node_point, _) in enumerate(self.tree):
            dist = np.linalg.norm(node_point - point)
            if dist < min_dist:
                min_dist = dist
                nearest_idx = i
        return nearest_idx
    
    def _steer(self, from_point, to_point):
        direction = to_point - from_point
        dist = np.linalg.norm(direction)
        if dist <= self.stepSize:
            return to_point.copy()
        direction = direction / dist
        return from_point + direction * self.stepSize
    
    def _isCollisionFree(self, point1, point2, n_checks=10):
        for alpha in np.linspace(0, 1, n_checks):
            check_point = point1 + alpha * (point2 - point1)
            for obstacle in self.obstaclesProcessed:
                if self._pointInObstacle(check_point, obstacle):
                    return False
        return True
    
    def _pointInObstacle(self, point, obstacle_vertices):
        if len(obstacle_vertices) < 3:
            return False
        min_bounds = np.min(obstacle_vertices, axis=0)
        max_bounds = np.max(obstacle_vertices, axis=0)
        margin = 0.1
        min_bounds -= margin
        max_bounds += margin
        return np.all(point >= min_bounds) and np.all(point <= max_bounds)
    
    def _extractPath(self):
        if len(self.tree) == 0:
            self.path = np.array([])
            return
        path_indices = [len(self.tree) - 1]
        current_idx = len(self.tree) - 1
        while current_idx >= 0:
            parent_idx = self.tree[current_idx][1]
            if parent_idx == -1:
                break
            path_indices.append(parent_idx)
            current_idx = parent_idx
        path_indices.reverse()
        self.path = np.array([self.tree[idx][0] for idx in path_indices])
    
    def _smoothPath(self):
        if self.path is None or len(self.path) < 3:
            self.smoothedPath = self.path.copy() if self.path is not None else np.array([])
            return
        smoothed = [self.path[0]]
        i = 0
        while i < len(self.path) - 1:
            for j in range(len(self.path) - 1, i, -1):
                if self._isCollisionFree(self.path[i], self.path[j]):
                    smoothed.append(self.path[j])
                    i = j
                    break
            else:
                i += 1
                if i < len(self.path):
                    smoothed.append(self.path[i])
        self.smoothedPath = np.array(smoothed)
