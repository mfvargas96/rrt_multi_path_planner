"""
RRT Planner - Intent-Aware
Agrega muestreo sesgado por vector de intención v_user.

Distribución de muestras por iteración:
  goalBias      (~15%) → directamente al goal
  intentionBias (~40%) → a lo largo de v_user si está disponible
  resto         (~45%) → aleatorio uniforme (exploración)
"""

import numpy as np
from scipy.spatial import distance


class RrtPlanner:

    def __init__(self, treesMax, seedsPerAxis, mode='extVector'):
        self.treesMax      = treesMax
        self.seedsPerAxis  = seedsPerAxis
        self.mode          = mode

        # Parámetros base
        self.stepSize      = 0.3
        self.goalBias      = 0.1
        self.maxIterations = 2000

        # ── Intent-Aware params ──────────────────────────────────────
        # intentionBias: fracción de muestras sesgadas hacia v_user
        # intentionHorizon: distancia máxima del punto muestreado en esa dirección
        # intentionSpread: desviación estándar del ruido gaussiano lateral
        # v_user: vector unitario de intención en frame mundo (None = inactivo)
        self.intentionBias    = 0.40
        self.intentionHorizon = 4.0
        self.intentionSpread  = 0.8
        self.v_user           = None
        # ─────────────────────────────────────────────────────────────

        self.startPoint          = None
        self.goalPoint           = None
        self.limits              = None
        self.obstacles           = None
        self.obstaclesProcessed  = []

        self.tree         = []
        self.path         = None
        self.smoothedPath = None

    # ─────────────────── Setup ───────────────────────────────────────

    def SetStartPoint(self, startPoint):
        self.startPoint = np.array(startPoint)

    def SetGoal(self, goalPoint):
        self.goalPoint = np.array(goalPoint)

    def SetLim(self, limits):
        self.limits = limits

    def SetObstacle(self, obstacles):
        self.obstacles = obstacles

    def GenerateObstacles(self):
        if self.obstacles is None:
            self.obstaclesProcessed = []
            return
        self.obstaclesProcessed = []
        if self.obstacles.ndim == 3:
            n_obstacles = self.obstacles.shape[2]
            for i in range(n_obstacles):
                vertices = self.obstacles[:, :, i]
                if vertices.shape[0] > 0:
                    self.obstaclesProcessed.append(vertices)
        else:
            if self.obstacles.shape[0] > 0:
                self.obstaclesProcessed.append(self.obstacles)

    # ─────────────────── Core RRT ────────────────────────────────────

    def Run(self):
        if self.startPoint is None or self.goalPoint is None:
            raise ValueError("Debe establecer punto de inicio y objetivo primero")

        self.tree  = [(self.startPoint.copy(), -1)]
        goal_reached = False
        iterations   = 0

        # Pre-calcular umbral para evitar if dentro del loop
        bias_goal   = self.goalBias
        bias_intent = self.goalBias + (
            self.intentionBias if self.v_user is not None else 0.0
        )

        while iterations < self.maxIterations and not goal_reached:

            r = np.random.random()

            if r < bias_goal:
                # ── Sesgo al goal ─────────────────────────────────────
                random_point = self.goalPoint.copy()

            elif r < bias_intent:
                # ── Sesgo de intención ────────────────────────────────
                # Punto a lo largo de v_user desde el start, con ruido gaussiano
                t     = np.random.uniform(0.0, self.intentionHorizon)
                noise = np.random.normal(0.0, self.intentionSpread, size=3)
                random_point = self.startPoint + self.v_user * t + noise

                # Mantener dentro de los límites
                if self.limits is not None:
                    random_point = np.clip(
                        random_point,
                        self.limits[:, 0],
                        self.limits[:, 1]
                    )
            else:
                # ── Aleatorio uniforme (exploración) ──────────────────
                random_point = self._generateRandomPoint()

            nearest_idx   = self._findNearestNode(random_point)
            nearest_point = self.tree[nearest_idx][0]
            new_point     = self._steer(nearest_point, random_point)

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
            # Fallback: línea directa
            self.path         = np.array([self.startPoint, self.goalPoint])
            self.smoothedPath = self.path.copy()

        return goal_reached

    # ─────────────────── Helpers ─────────────────────────────────────

    def _generateRandomPoint(self):
        if self.limits is None:
            return np.random.rand(3) * 5
        x = np.random.uniform(self.limits[0, 0], self.limits[0, 1])
        y = np.random.uniform(self.limits[1, 0], self.limits[1, 1])
        z = np.random.uniform(self.limits[2, 0], self.limits[2, 1])
        return np.array([x, y, z])

    def _findNearestNode(self, point):
        min_dist    = float('inf')
        nearest_idx = 0
        for i, (node_point, _) in enumerate(self.tree):
            d = np.linalg.norm(node_point - point)
            if d < min_dist:
                min_dist    = d
                nearest_idx = i
        return nearest_idx

    def _steer(self, from_point, to_point):
        direction = to_point - from_point
        dist = np.linalg.norm(direction)
        if dist <= self.stepSize:
            return to_point.copy()
        return from_point + (direction / dist) * self.stepSize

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
        min_bounds = np.min(obstacle_vertices, axis=0) - 0.1
        max_bounds = np.max(obstacle_vertices, axis=0) + 0.1
        return np.all(point >= min_bounds) and np.all(point <= max_bounds)

    def _extractPath(self):
        if len(self.tree) == 0:
            self.path = np.array([])
            return
        path_indices = [len(self.tree) - 1]
        current_idx  = len(self.tree) - 1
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
