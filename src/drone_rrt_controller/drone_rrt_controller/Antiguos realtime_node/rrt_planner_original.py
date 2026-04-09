"""
ImplementaciÃ³n del algoritmo RRT (Rapidly-exploring Random Tree) para planificaciÃ³n de caminos
"""

import numpy as np
from scipy.spatial import distance

class RrtPlanner:
    """
    Planificador de caminos usando el algoritmo RRT
    """
    
    def __init__(self, treesMax, seedsPerAxis, mode='extVector'):
        """
        Inicializa el planificador RRT
        
        Args:
            treesMax: NÃºmero mÃ¡ximo de nodos en el Ã¡rbol
            seedsPerAxis: NÃºmero de semillas por eje para inicializaciÃ³n
            mode: Modo de extensiÃ³n ('extVector' o 'standard')
        """
        self.treesMax = treesMax
        self.seedsPerAxis = seedsPerAxis
        self.mode = mode
        
        # ParÃ¡metros del algoritmo
        self.stepSize = 0.3  # TamaÃ±o del paso de expansiÃ³n
        self.goalBias = 0.1  # Probabilidad de seleccionar el objetivo
        self.maxIterations = 2000  # Iteraciones mÃ¡ximas
        
        # InicializaciÃ³n de variables
        self.startPoint = None
        self.goalPoint = None
        self.limits = None  # [rangeX, rangeY, rangeZ]
        self.obstacles = None
        self.obstaclesProcessed = []
        
        # Ãrbol RRT
        self.tree = []  # Lista de nodos [(x,y,z), parent_index]
        self.path = None  # Camino encontrado
        self.smoothedPath = None  # Camino suavizado
        
    def SetStartPoint(self, startPoint):
        """Establece el punto de inicio"""
        self.startPoint = np.array(startPoint)
        
    def SetGoal(self, goalPoint):
        """Establece el punto objetivo"""
        self.goalPoint = np.array(goalPoint)
        
    def SetLim(self, limits):
        """
        Establece los lÃ­mites del espacio de bÃºsqueda
        
        Args:
            limits: Array 3x2 con [[x_min, x_max], [y_min, y_max], [z_min, z_max]]
        """
        self.limits = limits
        
    def SetObstacle(self, obstacles):
        """Establece los obstÃ¡culos"""
        self.obstacles = obstacles
        
    def GenerateObstacles(self):
        """Procesa y genera representaciÃ³n interna de obstÃ¡culos"""
        if self.obstacles is None:
            self.obstaclesProcessed = []
            return
        
        self.obstaclesProcessed = []
        
        # Si es un array 3D
        if self.obstacles.ndim == 3:
            n_obstacles = self.obstacles.shape[2]
            for i in range(n_obstacles):
                vertices = self.obstacles[:, :, i]
                if vertices.shape[0] > 0:
                    self.obstaclesProcessed.append(vertices)
        else:
            # Si es un array 2D, tratarlo como un solo obstÃ¡culo
            if self.obstacles.shape[0] > 0:
                self.obstaclesProcessed.append(self.obstacles)
    
    def Run(self):
        """Ejecuta el algoritmo RRT para encontrar un camino"""
        if self.startPoint is None or self.goalPoint is None:
            raise ValueError("Debe establecer punto de inicio y objetivo primero")
        
        # Inicializar Ã¡rbol con punto de inicio
        self.tree = [(self.startPoint.copy(), -1)]  # (punto, Ã­ndice_padre)
        
        goal_reached = False
        iterations = 0
        
        while iterations < self.maxIterations and not goal_reached:
            # Generar punto aleatorio con sesgo hacia el objetivo
            if np.random.random() < self.goalBias:
                random_point = self.goalPoint.copy()
            else:
                random_point = self._generateRandomPoint()
            
            # Encontrar nodo mÃ¡s cercano en el Ã¡rbol
            nearest_idx = self._findNearestNode(random_point)
            nearest_point = self.tree[nearest_idx][0]
            
            # Extender desde el nodo mÃ¡s cercano hacia el punto aleatorio
            new_point = self._steer(nearest_point, random_point)
            
            # Verificar si el nuevo punto estÃ¡ libre de colisiones
            if self._isCollisionFree(nearest_point, new_point):
                # Agregar nuevo nodo al Ã¡rbol
                self.tree.append((new_point, nearest_idx))
                
                # Verificar si llegamos al objetivo
                dist_to_goal = np.linalg.norm(new_point - self.goalPoint)
                if dist_to_goal < self.stepSize:
                    goal_reached = True
                    # Agregar objetivo al Ã¡rbol
                    self.tree.append((self.goalPoint.copy(), len(self.tree) - 1))
            
            iterations += 1
        
        # Extraer camino si se encontrÃ³
        if goal_reached:
            self._extractPath()
            self._smoothPath()
        else:
            print(f"No se encontrÃ³ camino despuÃ©s de {iterations} iteraciones")
            # Crear camino directo como fallback
            self.path = np.array([self.startPoint, self.goalPoint])
            self.smoothedPath = self.path.copy()
        
        return goal_reached
    
    def _generateRandomPoint(self):
        """Genera un punto aleatorio dentro de los lÃ­mites"""
        if self.limits is None:
            # LÃ­mites por defecto
            return np.random.rand(3) * 5
        
        x = np.random.uniform(self.limits[0, 0], self.limits[0, 1])
        y = np.random.uniform(self.limits[1, 0], self.limits[1, 1])
        z = np.random.uniform(self.limits[2, 0], self.limits[2, 1])
        
        return np.array([x, y, z])
    
    def _findNearestNode(self, point):
        """Encuentra el Ã­ndice del nodo mÃ¡s cercano al punto dado"""
        min_dist = float('inf')
        nearest_idx = 0
        
        for i, (node_point, _) in enumerate(self.tree):
            dist = np.linalg.norm(node_point - point)
            if dist < min_dist:
                min_dist = dist
                nearest_idx = i
        
        return nearest_idx
    
    def _steer(self, from_point, to_point):
        """
        Extiende desde from_point hacia to_point con un tamaÃ±o de paso limitado
        
        Args:
            from_point: Punto de inicio
            to_point: Punto objetivo
        
        Returns:
            Nuevo punto a stepSize de distancia en direcciÃ³n a to_point
        """
        direction = to_point - from_point
        distance = np.linalg.norm(direction)
        
        if distance <= self.stepSize:
            return to_point.copy()
        
        # Normalizar y escalar
        direction = direction / distance
        new_point = from_point + direction * self.stepSize
        
        return new_point
    
    def _isCollisionFree(self, point1, point2, n_checks=10):
        """
        Verifica si el segmento entre point1 y point2 estÃ¡ libre de colisiones
        
        Args:
            point1: Punto inicial
            point2: Punto final
            n_checks: NÃºmero de puntos a verificar en el segmento
        
        Returns:
            True si estÃ¡ libre de colisiones, False en caso contrario
        """
        # Generar puntos intermedios
        for alpha in np.linspace(0, 1, n_checks):
            check_point = point1 + alpha * (point2 - point1)
            
            # Verificar colisiÃ³n con cada obstÃ¡culo
            for obstacle in self.obstaclesProcessed:
                if self._pointInObstacle(check_point, obstacle):
                    return False
        
        return True
    
    def _pointInObstacle(self, point, obstacle_vertices):
        """
        Verifica si un punto estÃ¡ dentro de un obstÃ¡culo
        SimplificaciÃ³n: verifica si el punto estÃ¡ dentro de la caja delimitadora
        
        Args:
            point: Punto a verificar [x, y, z]
            obstacle_vertices: VÃ©rtices del obstÃ¡culo (Nx3)
        
        Returns:
            True si el punto estÃ¡ dentro del obstÃ¡culo
        """
        if len(obstacle_vertices) < 3:
            return False
        
        # Obtener lÃ­mites del obstÃ¡culo
        min_bounds = np.min(obstacle_vertices, axis=0)
        max_bounds = np.max(obstacle_vertices, axis=0)
        
        # Agregar pequeÃ±o margen
        margin = 0.1
        min_bounds -= margin
        max_bounds += margin
        
        # Verificar si el punto estÃ¡ dentro de los lÃ­mites
        return np.all(point >= min_bounds) and np.all(point <= max_bounds)
    
    def _extractPath(self):
        """Extrae el camino desde el inicio hasta el objetivo"""
        if len(self.tree) == 0:
            self.path = np.array([])
            return
        
        # El Ãºltimo nodo deberÃ­a ser el objetivo
        path_indices = [len(self.tree) - 1]
        current_idx = len(self.tree) - 1
        
        # Retroceder hasta el inicio
        while current_idx >= 0:
            parent_idx = self.tree[current_idx][1]
            if parent_idx == -1:  # Llegamos al inicio
                break
            path_indices.append(parent_idx)
            current_idx = parent_idx
        
        # Invertir para obtener camino de inicio a objetivo
        path_indices.reverse()
        
        # Extraer puntos
        self.path = np.array([self.tree[idx][0] for idx in path_indices])
    
    def _smoothPath(self):
        """Suaviza el camino eliminando puntos innecesarios"""
        if self.path is None or len(self.path) < 3:
            self.smoothedPath = self.path.copy() if self.path is not None else np.array([])
            return
        
        smoothed = [self.path[0]]
        i = 0
        
        while i < len(self.path) - 1:
            # Intentar conectar directamente con puntos mÃ¡s lejanos
            for j in range(len(self.path) - 1, i, -1):
                if self._isCollisionFree(self.path[i], self.path[j]):
                    smoothed.append(self.path[j])
                    i = j
                    break
            else:
                # Si no se puede saltar, avanzar al siguiente punto
                i += 1
                if i < len(self.path):
                    smoothed.append(self.path[i])
        
        self.smoothedPath = np.array(smoothed)
