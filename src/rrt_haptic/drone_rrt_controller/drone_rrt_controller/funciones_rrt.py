"""
Funciones auxiliares para el algoritmo RRT
"""

import numpy as np

def limRRT(ptoXdep, ptoYdep, ptoZdep, posicionDrone, limites_relativos):
    """
    Calcula los lÃ­mites del espacio de bÃºsqueda para RRT
    
    Args:
        ptoXdep: Coordenadas X de puntos LIDAR
        ptoYdep: Coordenadas Y de puntos LIDAR
        ptoZdep: Coordenadas Z de puntos LIDAR
        posicionDrone: PosiciÃ³n actual del drone [x, y, z, yaw]
        limites_relativos: [x_min_rel, x_max_rel, y_min_rel, y_max_rel, z_min_rel, z_max_rel]
    
    Returns:
        Tupla (rangeX, rangeY, rangeZ) con lÃ­mites absolutos
    """
    pos_x, pos_y, pos_z = posicionDrone[0], posicionDrone[1], posicionDrone[2]
    
    # Calcular lÃ­mites basados en puntos LIDAR
    if len(ptoXdep) > 0:
        x_min_lidar = np.min(ptoXdep)
        x_max_lidar = np.max(ptoXdep)
        y_min_lidar = np.min(ptoYdep)
        y_max_lidar = np.max(ptoYdep)
        z_min_lidar = np.min(ptoZdep)
        z_max_lidar = np.max(ptoZdep)
    else:
        x_min_lidar = pos_x - 5
        x_max_lidar = pos_x + 5
        y_min_lidar = pos_y - 5
        y_max_lidar = pos_y + 5
        z_min_lidar = 0
        z_max_lidar = 3
    
    # Aplicar lÃ­mites relativos a la posiciÃ³n del drone
    rangeX = [pos_x + limites_relativos[0], pos_x + limites_relativos[1]]
    rangeY = [pos_y + limites_relativos[2], pos_y + limites_relativos[3]]
    rangeZ = [pos_z + limites_relativos[4], pos_z + limites_relativos[5]]
    
    # Asegurar que los lÃ­mites incluyen el espacio visible
    rangeX[0] = min(rangeX[0], x_min_lidar)
    rangeX[1] = max(rangeX[1], x_max_lidar)
    rangeY[0] = min(rangeY[0], y_min_lidar)
    rangeY[1] = max(rangeY[1], y_max_lidar)
    rangeZ[0] = max(rangeZ[0], 0)  # No bajar del suelo
    rangeZ[1] = min(rangeZ[1], z_max_lidar + 1)
    
    return rangeX, rangeY, rangeZ


def velocityPath(vels, posicionDrone, t_horizonte, sampling):
    """
    Genera un camino deseado basado en velocidades de entrada
    
    Args:
        vels: Velocidades [Vx, Vy, Vz, w] donde w es velocidad angular
        posicionDrone: PosiciÃ³n actual [x, y, z, yaw]
        t_horizonte: Tiempo de horizonte de predicciÃ³n (segundos)
        sampling: PerÃ­odo de muestreo (segundos)
    
    Returns:
        Array Nx3 con puntos del camino (X, Y, Z)
    """
    Vx, Vy, Vz, w = vels
    x0, y0, z0, yaw0 = posicionDrone
    
    # Generar vector de tiempo
    t = np.arange(0, t_horizonte + sampling, sampling)
    n_puntos = len(t)
    
    # Inicializar array de camino
    dPath = np.zeros((n_puntos, 3))
    
    # Calcular posiciones para cada instante de tiempo
    for i, ti in enumerate(t):
        # Actualizar orientaciÃ³n
        yaw_i = yaw0 + w * ti
        
        # Calcular desplazamiento en sistema de coordenadas del drone
        dx_local = Vx * ti
        dy_local = Vy * ti
        dz = Vz * ti
        
        # Transformar a coordenadas globales considerando rotaciÃ³n
        dx_global = dx_local * np.cos(yaw_i) - dy_local * np.sin(yaw_i)
        dy_global = dx_local * np.sin(yaw_i) + dy_local * np.cos(yaw_i)
        
        # Calcular posiciÃ³n absoluta
        dPath[i, 0] = x0 + dx_global
        dPath[i, 1] = y0 + dy_global
        dPath[i, 2] = z0 + dz
    
    return dPath


def deleteRepeatedVec(path, tolerance=1e-6):
    """
    Elimina puntos repetidos consecutivos en un camino
    
    Args:
        path: Array Nx3 con puntos del camino
        tolerance: Tolerancia para considerar puntos como iguales
    
    Returns:
        Array con puntos Ãºnicos consecutivos
    """
    if len(path) <= 1:
        return path
    
    # Calcular diferencias entre puntos consecutivos
    diffs = np.diff(path, axis=0)
    distancias = np.linalg.norm(diffs, axis=1)
    
    # Encontrar Ã­ndices donde la distancia es mayor que la tolerancia
    indices_unicos = np.concatenate([[0], np.where(distancias > tolerance)[0] + 1])
    
    return path[indices_unicos]


def closest2desiredPath(nPath, dPath, t_horizonte, sampling, cache=0):
    """
    Encuentra el camino mÃ¡s cercano al camino deseado
    
    Args:
        nPath: Lista de diccionarios con caminos generados
        dPath: Camino deseado (array Nx3)
        t_horizonte: Horizonte de tiempo
        sampling: PerÃ­odo de muestreo
        cache: ParÃ¡metro de cachÃ© (no usado en esta versiÃ³n)
    
    Returns:
        Tupla (closestPath, correlacion_max)
    """
    if len(nPath) == 0:
        return None, 0
    
    max_correlacion = -np.inf
    mejor_camino = None
    
    for i, path in enumerate(nPath):
        # Reconstruir array de puntos
        puntos = np.column_stack([path['x'], path['y'], path['z']])
        
        # Calcular correlaciÃ³n/similitud con el camino deseado
        # Usar distancia promedio como mÃ©trica inversa de similitud
        n_comparaciones = min(len(puntos), len(dPath))
        
        if n_comparaciones == 0:
            continue
        
        # Calcular distancia punto a punto
        distancias = np.linalg.norm(puntos[:n_comparaciones] - dPath[:n_comparaciones], axis=1)
        distancia_promedio = np.mean(distancias)
        
        # Convertir a correlaciÃ³n (menor distancia = mayor correlaciÃ³n)
        correlacion = 1.0 / (1.0 + distancia_promedio)
        
        if correlacion > max_correlacion:
            max_correlacion = correlacion
            mejor_camino = path
    
    return mejor_camino, max_correlacion
