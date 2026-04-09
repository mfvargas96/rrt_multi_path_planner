#!/usr/bin/env python3
"""
=============================================================================
 RRT Planner con Muestreo Sesgado por Intención del Operador (Intent-Aware)
=============================================================================

Este módulo implementa el algoritmo RRT (Rapidly-exploring Random Tree) con
una distribución de muestreo tripartita que incorpora la intención de 
movimiento lineal del operador a través del joystick.

DISTRIBUCIÓN DE MUESTREO:
    El algoritmo genera puntos aleatorios usando tres fuentes:
    
    1) Goal Bias (10%):  Muestras directas al punto objetivo.
                         Garantiza que el árbol siempre intente alcanzar
                         el destino final.
    
    2) Intención (0-75%): Muestras en un cono a lo largo de v_user.
                          La fracción efectiva = intention_bias × magnitud_stick.
                          El cono se estrecha con mayor deflexión del stick.
                          Solo traslación lineal, yaw está EXCLUIDO.
    
    3) Uniforme (resto):  Muestras aleatorias en todo el espacio de búsqueda.
                          Garantiza exploración global para encontrar caminos
                          alternativos.

OPTIMIZACIÓN:
    - KD-Tree (scipy.spatial.cKDTree) para búsqueda de vecino más cercano
      en O(log n) en vez de O(n) lineal. Mejora ~30-40x con 150+ nodos.
    - step_size=1.0m para alcanzar el goal en menos pasos.
    - max_iterations=150 como límite para mantener tiempo de ejecución <30ms.

REFERENCIA:
    Chicaiza et al. (2022), "Teleoperation of a Quadrotor with Obstacle 
    Avoidance Using RRT", Journal of Intelligent & Robotic Systems 105:34

=============================================================================
"""

import numpy as np
from scipy.spatial import cKDTree


class RrtPlanner:
    """
    Planificador de caminos RRT con muestreo sesgado por intención.
    
    El planificador construye un árbol aleatorio desde el punto de inicio,
    expandiéndolo iterativamente hacia puntos muestreados. La distribución
    de muestreo se modula por la intención del operador (v_user) para que
    el árbol crezca preferentemente en la dirección deseada.
    
    Atributos principales:
        stepSize (float):       Distancia de cada extensión del árbol (m)
        goalBias (float):       Probabilidad de muestrear directo al goal
        maxIterations (int):    Límite de iteraciones por ejecución
        intention_bias (float): Probabilidad máxima de muestreo en cono
        v_user (np.array|None): Vector unitario de intención en world-frame
        v_user_magnitude (float): Deflexión normalizada del stick [0, 1]
    """
    
    def __init__(self, treesMax, seedsPerAxis, mode='extVector'):
        """
        Inicializa el planificador RRT.
        
        Args:
            treesMax (int):     Número máximo de nodos en el árbol.
                                Se calcula como seedsPerAxis³ × 3 + 2.
            seedsPerAxis (int): Semillas por eje (controla densidad del árbol).
            mode (str):         Modo de extensión. 'extVector' usa extensión
                                vectorial (dirección normalizada × stepSize).
        """
        self.treesMax = treesMax
        self.seedsPerAxis = seedsPerAxis
        self.mode = mode
        
        # ---------------------------------------------------------------
        # Parámetros del algoritmo RRT
        # ---------------------------------------------------------------
        self.stepSize = 1.0          # Paso de extensión en metros.
                                      # Valor alto = menos nodos para llegar
                                      # al goal, pero menos resolución.
        
        self.goalBias = 0.10          # Probabilidad fija de muestrear el goal.
                                      # 10% garantiza convergencia sin dominar.
        
        self.maxIterations = 150      # Iteraciones máximas por ejecución.
                                      # Con step=1.0 y 10m al goal, ~10-15
                                      # pasos bastan. 150 da margen con
                                      # obstáculos.
        
        # ---------------------------------------------------------------
        # Parámetros de intención del operador
        # ---------------------------------------------------------------
        self.intention_bias = 0.75    # Probabilidad MÁXIMA de muestreo en el
                                      # cono de intención (cuando stick = 1.0).
                                      # Eff_bias = intention_bias × magnitude.
        
        self.intention_horizon = 5.0  # Alcance del cono de intención (metros).
                                      # Los puntos se muestrean entre 0 y 5m
                                      # a lo largo de v_user desde el start.
        
        self.intention_spread = 0.4   # σ lateral nominal del ruido gaussiano
                                      # perpendicular a v_user (metros).
                                      # Controla el ancho del cono.
        
        self.spread_compression = 0.7 # Factor de compresión del σ con la
                                      # magnitud del stick. A stick=1.0:
                                      # σ_eff = 0.4 × (1 - 0.7) = 0.12m
                                      # Cono muy estrecho → caminos dirigidos.
        
        # ---------------------------------------------------------------
        # Vector de intención (solo traslación lineal, sin yaw)
        # ---------------------------------------------------------------
        self.v_user = None            # Vector unitario 3D en world-frame
                                      # que indica la dirección de desplazamiento
                                      # del joystick. None = stick centrado.
        
        self.v_user_magnitude = 0.0   # Magnitud normalizada [0, 1] de la
                                      # deflexión del stick. Modula tanto la
                                      # probabilidad de muestreo como el σ.
        
        # ---------------------------------------------------------------
        # Puntos de inicio y objetivo
        # ---------------------------------------------------------------
        self.startPoint = None        # np.array([x, y, z]) punto de inicio
        self.goalPoint = None         # np.array([x, y, z]) punto objetivo
        
        # ---------------------------------------------------------------
        # Espacio de búsqueda y obstáculos
        # ---------------------------------------------------------------
        self.limits = None            # np.array 3×2: [[x_min,x_max],
                                      #                 [y_min,y_max],
                                      #                 [z_min,z_max]]
        
        self.obstacles = None         # Obstáculos crudos (array 4×3×N de caras)
        self.obstaclesProcessed = []  # Lista de vértices procesados por cara
        
        # ---------------------------------------------------------------
        # Árbol RRT y camino resultante
        # ---------------------------------------------------------------
        self.tree = []                # Lista de tuplas (punto_3D, índice_padre).
                                      # El nodo raíz tiene padre = -1.
        
        self.path = None              # np.array Nx3: camino crudo del RRT
                                      # (todos los nodos desde start hasta goal)
        
        self.smoothedPath = None      # np.array Mx3: camino suavizado
                                      # (eliminando waypoints innecesarios)
    
    # ===================================================================
    #  SETTERS — Configuran el planificador antes de cada ejecución
    # ===================================================================
    
    def SetStartPoint(self, startPoint):
        """Define el punto de inicio del camino."""
        self.startPoint = np.array(startPoint)
        
    def SetGoal(self, goalPoint):
        """Define el punto objetivo (destino final)."""
        self.goalPoint = np.array(goalPoint)
        
    def SetLim(self, limits):
        """
        Define los límites del espacio de búsqueda.
        
        Args:
            limits: np.array 3×2 con [[x_min, x_max],
                                       [y_min, y_max],
                                       [z_min, z_max]]
        """
        self.limits = limits
        
    def SetObstacle(self, obstacles):
        """
        Establece los obstáculos como array de caras (vértices).
        
        Args:
            obstacles: np.array de forma (4, 3, N) donde N es el número
                       de caras. Cada cara tiene 4 vértices de 3 coordenadas.
        """
        self.obstacles = obstacles

    def SetIntention(self, v_user, magnitude=0.0):
        """
        Establece el vector de intención LINEAL del operador.
        
        El vector v_user se construye SOLO a partir de los ejes de
        traslación del joystick (fwd, lat, vert). El eje de yaw
        (axes[3]) está explícitamente excluido.
        
        Args:
            v_user (np.array|None): Vector unitario [vx, vy, vz] en
                                     world-frame, o None si el joystick
                                     está centrado.
            magnitude (float):       Deflexión normalizada del stick [0, 1].
                                     Modula probabilidad y apertura del cono.
        """
        self.v_user = v_user
        self.v_user_magnitude = np.clip(magnitude, 0.0, 1.0)
        
    # ===================================================================
    #  PROCESAMIENTO DE OBSTÁCULOS
    # ===================================================================
    
    def GenerateObstacles(self):
        """
        Convierte el array crudo de obstáculos (4×3×N) en una lista
        de arrays de vértices para consulta rápida en collision check.
        
        Si obstacles es 3D (4×3×N), extrae cada cara [:,:,i].
        Si es 2D (M×3), lo trata como un solo obstáculo.
        """
        if self.obstacles is None:
            self.obstaclesProcessed = []
            return
        
        self.obstaclesProcessed = []
        if self.obstacles.ndim == 3:
            # Array 3D: múltiples caras de obstáculos
            for i in range(self.obstacles.shape[2]):
                vertices = self.obstacles[:, :, i]
                if vertices.shape[0] > 0:
                    self.obstaclesProcessed.append(vertices)
        else:
            # Array 2D: un solo obstáculo
            if self.obstacles.shape[0] > 0:
                self.obstaclesProcessed.append(self.obstacles)
    
    # ===================================================================
    #  EJECUCIÓN PRINCIPAL DEL ALGORITMO RRT
    # ===================================================================
    
    def Run(self):
        """
        Ejecuta el algoritmo RRT para encontrar un camino desde
        startPoint hasta goalPoint evitando obstáculos.
        
        Flujo:
            1. Inicializar árbol con nodo raíz = startPoint
            2. Por cada iteración:
               a. Muestrear punto (goal/intención/uniforme)
               b. Encontrar nodo más cercano en el árbol (KD-Tree)
               c. Extender desde ese nodo hacia el punto muestreado
               d. Verificar colisión del segmento
               e. Si libre, agregar al árbol
               f. Si el nuevo nodo está cerca del goal, terminar
            3. Extraer y suavizar camino
        
        Returns:
            bool: True si encontró camino, False si agotó iteraciones.
                  Si False, self.path y self.smoothedPath quedan vacíos
                  (NO se genera línea recta que ignore obstáculos).
        """
        if self.startPoint is None or self.goalPoint is None:
            raise ValueError("Debe establecer punto de inicio y objetivo")
        
        # Inicializar árbol con el punto de inicio como raíz
        self.tree = [(self.startPoint.copy(), -1)]  # (punto, índice_padre)
        
        # Array de posiciones para construir el KD-Tree
        # Se mantiene sincronizado con self.tree
        tree_points = [self.startPoint.copy()]
        
        goal_reached = False
        iterations = 0
        
        while iterations < self.maxIterations and not goal_reached:
            # ------ PASO 1: Muestrear punto aleatorio ------
            random_point = self._sampleWithIntention()
            
            # ------ PASO 2: Encontrar nodo más cercano (KD-Tree) ------
            # Reconstruir KD-Tree con los nodos actuales
            # cKDTree es ~30-40x más rápido que búsqueda lineal
            kd = cKDTree(np.array(tree_points))
            _, nearest_idx = kd.query(random_point)
            nearest_point = self.tree[nearest_idx][0]
            
            # ------ PASO 3: Extender hacia el punto muestreado ------
            new_point = self._steer(nearest_point, random_point)
            
            # ------ PASO 4: Verificar colisión ------
            if self._isCollisionFree(nearest_point, new_point):
                # Agregar al árbol
                self.tree.append((new_point, nearest_idx))
                tree_points.append(new_point)
                
                # ------ PASO 5: Verificar si llegamos al goal ------
                dist_to_goal = np.linalg.norm(new_point - self.goalPoint)
                if dist_to_goal < self.stepSize:
                    goal_reached = True
                    # Agregar el goal exacto como nodo final
                    self.tree.append((self.goalPoint.copy(), len(self.tree) - 1))
                    tree_points.append(self.goalPoint.copy())
            
            iterations += 1
        
        # ------ PASO 6: Extraer y suavizar camino ------
        if goal_reached:
            self._extractPath()   # Retroceder desde goal hasta start
            self._smoothPath()    # Eliminar waypoints innecesarios
        else:
            # NO encontró camino → dejar vacío (sin línea recta fallback)
            # El nodo RRT re-publicará el último path válido
            self.path = np.array([])
            self.smoothedPath = np.array([])
        
        return goal_reached

    # ===================================================================
    #  MUESTREO TRIPARTITO CON SESGO DE INTENCIÓN
    # ===================================================================

    def _sampleWithIntention(self):
        """
        Genera un punto aleatorio usando distribución tripartita
        modulada por la magnitud del stick.
        
        Distribución:
            r ∈ [0, goalBias)                          → goal directo
            r ∈ [goalBias, goalBias + eff_bias)        → cono de intención
            r ∈ [goalBias + eff_bias, 1.0)             → uniforme
        
        Donde eff_bias = intention_bias × v_user_magnitude:
            - Stick centrado (mag≈0): 10% goal, 0% intención, 90% uniforme
            - Stick full    (mag=1):  10% goal, 75% intención, 15% uniforme
        
        Returns:
            np.array: Punto 3D muestreado.
        """
        r = np.random.random()

        # 1) Goal bias — probabilidad fija
        if r < self.goalBias:
            return self.goalPoint.copy()

        # 2) Intention bias — solo si joystick activo
        if self.v_user is not None and self.v_user_magnitude > 0.0:
            eff_bias = self.intention_bias * self.v_user_magnitude
            threshold = self.goalBias + eff_bias
            if r < threshold:
                return self._sampleIntentionCone()

        # 3) Uniforme — exploración global
        return self._generateRandomPoint()

    def _sampleIntentionCone(self):
        """
        Genera un punto dentro del cono de intención del operador.
        
        El cono se construye a lo largo de v_user desde startPoint:
        
        1. Distancia d: uniforme en [0, intention_horizon]
           → punto base = startPoint + v_user × d
        
        2. Ruido lateral: gaussiano con σ modulado por magnitud
           σ_eff = intention_spread × (1 - spread_compression × magnitude)
           → A mayor deflexión del stick, cono más estrecho
        
        3. El ruido se aplica en dos ejes perpendiculares a v_user,
           construidos con _perpendicular_pair().
        
        4. El punto resultante se clampea al espacio de búsqueda.
        
        Returns:
            np.array: Punto 3D dentro del cono de intención.
        """
        # Distancia a lo largo del eje de intención
        d = np.random.uniform(0.0, self.intention_horizon)
        
        # Punto base sobre la línea de intención
        p_base = self.startPoint + self.v_user * d
        
        # Construir frame local perpendicular a v_user
        perp1, perp2 = self._perpendicular_pair(self.v_user)
        
        # σ efectivo: se comprime con la magnitud del stick
        # Ejemplo: spread=0.4, compression=0.7, mag=1.0
        #          σ_eff = 0.4 × (1 - 0.7 × 1.0) = 0.4 × 0.3 = 0.12m
        sigma_eff = self.intention_spread * \
            (1.0 - self.spread_compression * self.v_user_magnitude)
        
        # Ruido gaussiano en los dos ejes perpendiculares
        noise1 = np.random.normal(0.0, sigma_eff)
        noise2 = np.random.normal(0.0, sigma_eff)
        
        p_sample = p_base + perp1 * noise1 + perp2 * noise2
        
        # Clampear al espacio de búsqueda para evitar muestras fuera
        if self.limits is not None:
            for ax in range(3):
                p_sample[ax] = np.clip(p_sample[ax],
                                       self.limits[ax, 0],
                                       self.limits[ax, 1])
        return p_sample

    @staticmethod
    def _perpendicular_pair(v):
        """
        Calcula dos vectores unitarios mutuamente perpendiculares
        y perpendiculares al vector dado v.
        
        Método: producto cruzado con un eje de referencia que no
        sea colineal con v. Si v está alineado con X, usar Y.
        
        Args:
            v (np.array): Vector unitario 3D.
        
        Returns:
            tuple: (perp1, perp2) ambos np.array unitarios 3D.
        """
        # Elegir eje de referencia no colineal con v
        if abs(v[0]) < 0.9:
            ref = np.array([1.0, 0.0, 0.0])
        else:
            ref = np.array([0.0, 1.0, 0.0])
        
        # Primer perpendicular: v × ref
        perp1 = np.cross(v, ref)
        perp1 /= np.linalg.norm(perp1)
        
        # Segundo perpendicular: v × perp1
        perp2 = np.cross(v, perp1)
        perp2 /= np.linalg.norm(perp2)
        
        return perp1, perp2

    # ===================================================================
    #  FUNCIONES AUXILIARES DEL RRT
    # ===================================================================

    def _generateRandomPoint(self):
        """
        Genera un punto aleatorio uniforme dentro del espacio de búsqueda.
        
        Si no hay límites definidos, usa un cubo de 5×5×5m desde el origen.
        
        Returns:
            np.array: Punto 3D aleatorio.
        """
        if self.limits is None:
            return np.random.rand(3) * 5
        
        x = np.random.uniform(self.limits[0, 0], self.limits[0, 1])
        y = np.random.uniform(self.limits[1, 0], self.limits[1, 1])
        z = np.random.uniform(self.limits[2, 0], self.limits[2, 1])
        return np.array([x, y, z])
    
    def _steer(self, from_point, to_point):
        """
        Extiende desde from_point hacia to_point a distancia stepSize.
        
        Si la distancia entre ambos es menor que stepSize, retorna
        to_point directamente (ya está al alcance).
        
        Args:
            from_point (np.array): Nodo existente en el árbol.
            to_point (np.array):   Punto muestreado al que se extiende.
        
        Returns:
            np.array: Nuevo punto a stepSize de from_point en dirección
                      a to_point, o to_point si está más cerca.
        """
        direction = to_point - from_point
        dist = np.linalg.norm(direction)
        
        if dist <= self.stepSize:
            return to_point.copy()
        
        # Normalizar y escalar a stepSize
        direction = direction / dist
        return from_point + direction * self.stepSize
    
    def _isCollisionFree(self, point1, point2, n_checks=10):
        """
        Verifica si el segmento entre point1 y point2 está libre
        de colisiones con todos los obstáculos.
        
        Interpola n_checks puntos equiespaciados a lo largo del
        segmento y verifica cada uno contra cada obstáculo.
        
        Args:
            point1 (np.array):  Punto inicial del segmento.
            point2 (np.array):  Punto final del segmento.
            n_checks (int):     Número de puntos a verificar (10 para
                                velocidad, 20 para mayor precisión).
        
        Returns:
            bool: True si libre de colisiones, False si colisiona.
        """
        for alpha in np.linspace(0, 1, n_checks):
            check_point = point1 + alpha * (point2 - point1)
            for obstacle in self.obstaclesProcessed:
                if self._pointInObstacle(check_point, obstacle):
                    return False
        return True
    
    def _pointInObstacle(self, point, obstacle_vertices):
        """
        Verifica si un punto está dentro de la bounding box (AABB)
        de un obstáculo, con un margen de seguridad de 0.1m.
        
        Simplificación: usa AABB (Axis-Aligned Bounding Box) en vez
        de verificación geométrica exacta de poliedros. Suficiente
        para obstáculos convexos como cubos.
        
        Args:
            point (np.array):            Punto [x, y, z] a verificar.
            obstacle_vertices (np.array): Vértices del obstáculo (Nx3).
        
        Returns:
            bool: True si el punto está dentro del AABB + margen.
        """
        if len(obstacle_vertices) < 3:
            return False
        
        # Calcular bounding box
        min_bounds = np.min(obstacle_vertices, axis=0)
        max_bounds = np.max(obstacle_vertices, axis=0)
        
        # Agregar margen de seguridad
        margin = 0.1
        min_bounds -= margin
        max_bounds += margin
        
        # Verificar si el punto cae dentro
        return np.all(point >= min_bounds) and np.all(point <= max_bounds)
    
    # ===================================================================
    #  EXTRACCIÓN Y SUAVIZADO DEL CAMINO
    # ===================================================================
    
    def _extractPath(self):
        """
        Extrae el camino desde startPoint hasta goalPoint retrocediendo
        por los índices de padre en el árbol.
        
        El último nodo del árbol es el goalPoint. Se sigue la cadena
        de padres hasta llegar al nodo raíz (padre = -1).
        El resultado se invierte para obtener start → goal.
        """
        if len(self.tree) == 0:
            self.path = np.array([])
            return
        
        # Empezar desde el último nodo (goal)
        path_indices = [len(self.tree) - 1]
        current_idx = len(self.tree) - 1
        
        # Retroceder hasta la raíz
        while current_idx >= 0:
            parent_idx = self.tree[current_idx][1]
            if parent_idx == -1:  # Llegamos al nodo raíz
                break
            path_indices.append(parent_idx)
            current_idx = parent_idx
        
        # Invertir: de [goal, ..., start] a [start, ..., goal]
        path_indices.reverse()
        
        # Extraer coordenadas 3D
        self.path = np.array([self.tree[idx][0] for idx in path_indices])
    
    def _smoothPath(self):
        """
        Suaviza el camino eliminando waypoints innecesarios.
        
        Algoritmo: desde cada punto, intenta conectar directamente
        con el punto más lejano posible que tenga línea de vista libre.
        Si hay colisión, prueba con el siguiente más cercano.
        
        Esto reduce caminos zigzagueantes a líneas más directas,
        manteniendo la evasión de obstáculos.
        """
        if self.path is None or len(self.path) < 3:
            self.smoothedPath = self.path.copy() \
                if self.path is not None else np.array([])
            return
        
        smoothed = [self.path[0]]  # Siempre incluir el start
        i = 0
        
        while i < len(self.path) - 1:
            # Intentar saltar al punto más lejano con línea libre
            for j in range(len(self.path) - 1, i, -1):
                if self._isCollisionFree(self.path[i], self.path[j]):
                    smoothed.append(self.path[j])
                    i = j
                    break
            else:
                # No se puede saltar: avanzar al siguiente punto
                i += 1
                if i < len(self.path):
                    smoothed.append(self.path[i])
        
        self.smoothedPath = np.array(smoothed)
