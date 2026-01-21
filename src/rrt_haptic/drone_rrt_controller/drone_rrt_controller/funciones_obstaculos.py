"""
Funciones para generaciÃ³n y procesamiento de obstÃ¡culos
"""

import numpy as np

def generadorObstaculos(bordes):
    """
    Genera una matriz de obstÃ¡culos a partir de los bordes de planos
    
    Args:
        bordes: Lista de arrays con puntos de borde de cada plano
    
    Returns:
        Array 3D donde cada slice [:,:,i] representa un obstÃ¡culo (cuadrilÃ¡tero)
    """
    if len(bordes) == 0:
        return np.zeros((4, 3, 1))
    
    # Determinar el nÃºmero mÃ¡ximo de puntos en cualquier borde
    max_puntos = max([borde.shape[0] for borde in bordes])
    n_bordes = len(bordes)
    
    # Crear array 3D: (max_puntos, 3, n_bordes)
    obstacles = np.zeros((max_puntos, 3, n_bordes))
    
    for i, borde in enumerate(bordes):
        n_puntos = borde.shape[0]
        obstacles[:n_puntos, :, i] = borde
        
        # Si el borde tiene menos puntos que max_puntos, repetir el Ãºltimo punto
        if n_puntos < max_puntos:
            obstacles[n_puntos:, :, i] = borde[-1, :]
    
    return obstacles


def bordesConSeguros(bordes, margen_seguridad=0.3):
    """
    Genera bordes con margen de seguridad para evitar colisiones
    Expande los obstÃ¡culos para considerar el tamaÃ±o del drone
    
    Args:
        bordes: Lista de arrays con puntos de borde
        margen_seguridad: Margen adicional en metros para seguridad
    
    Returns:
        Lista de arrays con bordes expandidos
    """
    bordesSeg = []
    
    for borde in bordes:
        if len(borde) < 3:
            bordesSeg.append(borde)
            continue
        
        # Calcular centro del borde
        centro = np.mean(borde, axis=0)
        
        # Expandir puntos desde el centro
        borde_expandido = np.zeros_like(borde)
        for i, punto in enumerate(borde):
            direccion = punto - centro
            norma = np.linalg.norm(direccion)
            
            if norma > 0:
                # Expandir en la direcciÃ³n desde el centro
                direccion_normalizada = direccion / norma
                borde_expandido[i] = punto + direccion_normalizada * margen_seguridad
            else:
                borde_expandido[i] = punto
        
        # TambiÃ©n expandir en Z (altura) y ancho
        borde_expandido[:, 2] += margen_seguridad  # Altura
        
        bordesSeg.append(borde_expandido)
    
    return bordesSeg


def expandir_obstaculo_rectangular(vertices, margen_x=0.2, margen_y=0.2, margen_z=0.2):
    """
    Expande un obstÃ¡culo rectangular en todas las direcciones
    
    Args:
        vertices: Array Nx3 con vÃ©rtices del obstÃ¡culo
        margen_x: ExpansiÃ³n en direcciÃ³n X
        margen_y: ExpansiÃ³n en direcciÃ³n Y
        margen_z: ExpansiÃ³n en direcciÃ³n Z
    
    Returns:
        Array con vÃ©rtices expandidos
    """
    vertices_exp = vertices.copy()
    centro = np.mean(vertices, axis=0)
    
    for i in range(len(vertices)):
        # Expandir en X e Y basÃ¡ndose en la posiciÃ³n relativa al centro
        if vertices[i, 0] > centro[0]:
            vertices_exp[i, 0] += margen_x
        else:
            vertices_exp[i, 0] -= margen_x
            
        if vertices[i, 1] > centro[1]:
            vertices_exp[i, 1] += margen_y
        else:
            vertices_exp[i, 1] -= margen_y
        
        # Expandir en Z (siempre hacia arriba para obstÃ¡culos)
        vertices_exp[i, 2] += margen_z
    
    return vertices_exp
