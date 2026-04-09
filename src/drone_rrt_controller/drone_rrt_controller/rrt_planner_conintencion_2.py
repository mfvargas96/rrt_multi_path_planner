"""
Implementación del algoritmo RRT con muestreo sesgado por intención del operador
(Intent-Aware RRT) — solo desplazamiento lineal, sin componente rotacional.

Distribución de muestreo tripartita modulada por magnitud del stick:
  - goal_bias:                          fracción fija hacia el goal
  - intention_bias * stick_magnitude:   fracción modulada hacia v_user
  - resto:                              uniforme

Cuando v_user es None (joystick inactivo), toda la fracción de intención
se redistribuye al muestreo uniforme.

A mayor deflexión del stick:
  - Mayor probabilidad de muestrear en la dirección de intención
  - Menor dispersión lateral (cono más estrecho)

Ref: Chicaiza et al. (2022), J. Intell. Robot. Syst. 105:34
"""

import numpy as np
from scipy.spatial import distance


class RrtPlanner:
    
    def __init__(self, treesMax, seedsPerAxis, mode='extVector'):
        self.treesMax = treesMax
        self.seedsPerAxis = seedsPerAxis
        self.mode = mode
        
        # Parámetros base del algoritmo
        self.stepSize = 0.3
        self.goalBias = 0.15        # P(sample = goal) — fija
        self.maxIterations = 2000
        
        # --- Parámetros de intención del operador ---
        self.intention_bias = 0.50   # P máxima de muestreo en cono (a stick=1.0)
        self.intention_horizon = 4.0 # metros de alcance a lo largo de v_user
        self.intention_spread = 0.6  # σ lateral nominal (m) a stick mínimo
        self.spread_compression = 0.6  # factor de compresión: a stick=1.0,
                                       # spread_eff = spread * (1 - compression)
        
        # Vector de intención (solo traslación lineal, sin yaw)
        self.v_user = None           # vector unitario 3D world-frame, o None
        self.v_user_magnitude = 0.0  # magnitud del stick [0, 1]
        
        # Estado
        self.startPoint = None
        self.goalPoint = None
        self.limits = None
        self.obstacles = None
        self.obstaclesProcessed = []
        
        # Árbol RRT
        self.tree = []
        self.path = None
        self.smoothedPath = None
        
    # ----------------------------------------------------------------
    #  Setters
    # ----------------------------------------------------------------
    def SetStartPoint(self, startPoint):
        self.startPoint = np.array(startPoint)
        
    def SetGoal(self, goalPoint):
        self.goalPoint = np.array(goalPoint)
        
    def SetLim(self, limits):
        self.limits = limits
        
    def SetObstacle(self, obstacles):
        self.obstacles = obstacles

    def SetIntention(self, v_user, magnitude=0.0):
        """
        Establece el vector de intención LINEAL del operador.
        
        Args:
            v_user: np.array([vx, vy, vz]) unitario en world-frame,
                    o None si el joystick está centrado.
                    Este vector representa SOLO desplazamiento lineal
                    (axes[0]=lateral, axes[1]=fwd, axes[2]=vert).
                    El eje de yaw (axes[3]) está explícitamente excluido.
            magnitude: float [0, 1] — deflexión normalizada del stick.
                    Modula la probabilidad de muestreo y la apertura del cono.
        """
        self.v_user = v_user
        self.v_user_magnitude = np.clip(magnitude, 0.0, 1.0)
        
    # ----------------------------------------------------------------
    #  Generación de obstáculos
    # ----------------------------------------------------------------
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
    
    # ----------------------------------------------------------------
    #  Ejecución principal
    # ----------------------------------------------------------------
    def Run(self):
        if self.startPoint is None or self.goalPoint is None:
            raise ValueError("Debe establecer punto de inicio y objetivo primero")
        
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
            self.path = np.array([self.startPoint, self.goalPoint])
            self.smoothedPath = self.path.copy()
        
        return goal_reached

    # ----------------------------------------------------------------
    #  Muestreo tripartito modulado por magnitud del stick
    # ----------------------------------------------------------------
    def _sampleWithIntention(self):
        """
        Distribución tripartita modulada:

          [0, goalBias)                                → goal
          [goalBias, goalBias + eff_intention_bias)    → cono de intención lineal
          [goalBias + eff_intention_bias, 1.0)         → uniforme

        eff_intention_bias = intention_bias * v_user_magnitude
          → stick centrado (mag≈0):  ~0% intención, ~85% uniforme
          → stick a tope  (mag≈1):  ~50% intención, ~35% uniforme

        eff_spread = intention_spread * (1 - spread_compression * magnitude)
          → stick centrado: σ = 0.6m  (cono ancho)
          → stick a tope:  σ = 0.24m (cono estrecho, caminos muy dirigidos)
        """
        r = np.random.random()

        # 1) Goal bias — siempre fijo
        if r < self.goalBias:
            return self.goalPoint.copy()

        # 2) Intention bias — solo si joystick activo con desplazamiento lineal
        if self.v_user is not None and self.v_user_magnitude > 0.0:
            eff_bias = self.intention_bias * self.v_user_magnitude
            threshold = self.goalBias + eff_bias
            if r < threshold:
                return self._sampleIntentionCone()

        # 3) Uniforme
        return self._generateRandomPoint()

    def _sampleIntentionCone(self):
        """
        Genera un punto a lo largo del vector de intención lineal v_user.
        
        - Distancia a lo largo de v_user: uniforme [0, intention_horizon]
        - Ruido lateral gaussiano con σ efectivo modulado por magnitud:
            σ_eff = intention_spread * (1 - spread_compression * magnitude)
          
        Esto garantiza que al empujar fuerte el stick (ej. full derecha),
        los puntos muestreados se concentran en un cono estrecho hacia
        esa dirección, aumentando la probabilidad de que el RRT genere
        caminos que vayan hacia allá.
        """
        # Distancia a lo largo de v_user
        d = np.random.uniform(0.0, self.intention_horizon)
        
        # Punto base sobre el eje de intención lineal
        p_base = self.startPoint + self.v_user * d
        
        # Frame local perpendicular a v_user
        perp1, perp2 = self._perpendicular_pair(self.v_user)
        
        # σ efectivo: se comprime con la magnitud del stick
        sigma_eff = self.intention_spread * \
            (1.0 - self.spread_compression * self.v_user_magnitude)
        
        # Ruido lateral gaussiano
        noise1 = np.random.normal(0.0, sigma_eff)
        noise2 = np.random.normal(0.0, sigma_eff)
        
        p_sample = p_base + perp1 * noise1 + perp2 * noise2
        
        # Clamp dentro de los límites del espacio de búsqueda
        if self.limits is not None:
            for ax in range(3):
                p_sample[ax] = np.clip(p_sample[ax],
                                       self.limits[ax, 0],
                                       self.limits[ax, 1])
        
        return p_sample

    @staticmethod
    def _perpendicular_pair(v):
        """
        Dado un vector unitario v, devuelve dos vectores unitarios
        mutuamente perpendiculares y perpendiculares a v.
        """
        if abs(v[0]) < 0.9:
            ref = np.array([1.0, 0.0, 0.0])
        else:
            ref = np.array([0.0, 1.0, 0.0])
        
        perp1 = np.cross(v, ref)
        perp1 /= np.linalg.norm(perp1)
        perp2 = np.cross(v, perp1)
        perp2 /= np.linalg.norm(perp2)
        return perp1, perp2

    # ----------------------------------------------------------------
    #  Helpers originales
    # ----------------------------------------------------------------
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
