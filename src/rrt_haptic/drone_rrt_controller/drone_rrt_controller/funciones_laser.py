"""
Funciones para procesamiento de datos LIDAR
"""

import numpy as np

def noProfundidad(ptoXdep, ptoYdep, ptoZdep, max_depth=10.0):
    """
    Elimina puntos con profundidad excesiva o valores no vÃ¡lidos
    
    Args:
        ptoXdep: Array con coordenadas X
        ptoYdep: Array con coordenadas Y
        ptoZdep: Array con coordenadas Z
        max_depth: Profundidad mÃ¡xima permitida
    
    Returns:
        Tupla con arrays filtrados (X, Y, Z)
    """
    # Convertir a arrays numpy si no lo son
    ptoXdep = np.array(ptoXdep)
    ptoYdep = np.array(ptoYdep)
    ptoZdep = np.array(ptoZdep)
    
    # Calcular distancia desde el origen
    distancias = np.sqrt(ptoXdep**2 + ptoYdep**2 + ptoZdep**2)
    
    # Filtrar puntos vÃ¡lidos
    mask = (distancias < max_depth) & np.isfinite(distancias)
    
    return ptoXdep[mask], ptoYdep[mask], ptoZdep[mask]


def segmentadorPlanos(ptoXdep, ptoYdep, ptoZdep, umbrals, yaw=0):
    """
    Segmenta puntos en diferentes planos basÃ¡ndose en clustering espacial
    
    Args:
        ptoXdep: Coordenadas X de puntos
        ptoYdep: Coordenadas Y de puntos
        ptoZdep: Coordenadas Z de puntos
        umbrals: Umbrales para segmentaciÃ³n [umbralX, umbralY, umbralZ]
        yaw: Ãngulo de orientaciÃ³n del drone
    
    Returns:
        Array con Ã­ndices de segmento para cada punto
    """
    n_puntos = len(ptoXdep)
    segmentosIndx = np.zeros(n_puntos, dtype=int)
    
    if n_puntos < 3:
        return segmentosIndx
    
    puntos = np.column_stack([ptoXdep, ptoYdep, ptoZdep])
    
    # Detectar planos principales basÃ¡ndose en varianza
    std_x = np.std(ptoXdep)
    std_y = np.std(ptoYdep)
    std_z = np.std(ptoZdep)
    
    # Identificar planos verticales perpendiculares a X (paredes frontales/traseras)
    planos_x = []
    valores_x_unicos = []
    for i, punto in enumerate(puntos):
        x_val = punto[0]
        # Buscar si ya existe un plano cercano en X
        encontrado = False
        for j, x_ref in enumerate(valores_x_unicos):
            if abs(x_val - x_ref) < umbrals[0]:
                planos_x.append(j)
                encontrado = True
                break
        if not encontrado:
            valores_x_unicos.append(x_val)
            planos_x.append(len(valores_x_unicos) - 1)
    
    # Identificar planos verticales perpendiculares a Y (paredes laterales)
    planos_y = []
    valores_y_unicos = []
    for i, punto in enumerate(puntos):
        y_val = punto[1]
        encontrado = False
        for j, y_ref in enumerate(valores_y_unicos):
            if abs(y_val - y_ref) < umbrals[1]:
                planos_y.append(j)
                encontrado = True
                break
        if not encontrado:
            valores_y_unicos.append(y_val)
            planos_y.append(len(valores_y_unicos) - 1)
    
    # Identificar planos horizontales (suelo/techo)
    planos_z = []
    valores_z_unicos = []
    for i, punto in enumerate(puntos):
        z_val = punto[2]
        encontrado = False
        for j, z_ref in enumerate(valores_z_unicos):
            if abs(z_val - z_ref) < umbrals[2]:
                planos_z.append(j)
                encontrado = True
                break
        if not encontrado:
            valores_z_unicos.append(z_val)
            planos_z.append(len(valores_z_unicos) - 1)
    
    # Asignar ID de segmento Ãºnico basÃ¡ndose en la combinaciÃ³n de planos
    segmento_dict = {}
    segmento_actual = 0
    
    for i in range(n_puntos):
        # Crear clave Ãºnica para cada combinaciÃ³n de planos
        clave = (planos_x[i], planos_y[i], planos_z[i])
        
        if clave not in segmento_dict:
            segmento_dict[clave] = segmento_actual
            segmento_actual += 1
        
        segmentosIndx[i] = segmento_dict[clave]
    
    return segmentosIndx


def bordesPlanos(ptoXdep, ptoYdep, ptoZdep, segmentosIndx, umbral=0.2):
    """
    Extrae los bordes de los planos segmentados
    
    Args:
        ptoXdep: Coordenadas X
        ptoYdep: Coordenadas Y
        ptoZdep: Coordenadas Z
        segmentosIndx: Ãndices de segmento para cada punto
        umbral: Umbral para determinar bordes
    
    Returns:
        Tupla (bordes, bordesIndx)
        - bordes: Lista de arrays con puntos de borde de cada segmento
        - bordesIndx: Ãndices de los segmentos
    """
    puntos = np.column_stack([ptoXdep, ptoYdep, ptoZdep])
    n_segmentos = int(np.max(segmentosIndx)) + 1
    
    bordes = []
    bordesIndx = []
    
    # Agrupar puntos por segmento
    for seg_id in range(n_segmentos):
        # Obtener puntos del segmento
        mask = segmentosIndx == seg_id
        puntos_segmento = puntos[mask]
        
        if len(puntos_segmento) < 4:
            continue
        
        # Detectar si es un plano vertical (pared)
        std_x = np.std(puntos_segmento[:, 0])
        std_y = np.std(puntos_segmento[:, 1])
        std_z = np.std(puntos_segmento[:, 2])
        
        # Determinar orientaciÃ³n del plano
        if std_x < 0.2 and std_y > 0.3:  # Plano perpendicular a X (pared frontal/trasera)
            x_mean = np.mean(puntos_segmento[:, 0])
            y_min, y_max = np.min(puntos_segmento[:, 1]), np.max(puntos_segmento[:, 1])
            z_min, z_max = np.min(puntos_segmento[:, 2]), np.max(puntos_segmento[:, 2])
            
            # Crear cuadrilÃ¡tero vertical
            borde_puntos = np.array([
                [x_mean, y_min, z_min],
                [x_mean, y_max, z_min],
                [x_mean, y_max, z_max],
                [x_mean, y_min, z_max]
            ])
            
        elif std_y < 0.2 and std_x > 0.3:  # Plano perpendicular a Y (pared lateral)
            y_mean = np.mean(puntos_segmento[:, 1])
            x_min, x_max = np.min(puntos_segmento[:, 0]), np.max(puntos_segmento[:, 0])
            z_min, z_max = np.min(puntos_segmento[:, 2]), np.max(puntos_segmento[:, 2])
            
            # Crear cuadrilÃ¡tero vertical
            borde_puntos = np.array([
                [x_min, y_mean, z_min],
                [x_max, y_mean, z_min],
                [x_max, y_mean, z_max],
                [x_min, y_mean, z_max]
            ])
            
        elif std_z < 0.2:  # Plano horizontal (suelo/techo)
            z_mean = np.mean(puntos_segmento[:, 2])
            x_min, x_max = np.min(puntos_segmento[:, 0]), np.max(puntos_segmento[:, 0])
            y_min, y_max = np.min(puntos_segmento[:, 1]), np.max(puntos_segmento[:, 1])
            
            # Crear cuadrilÃ¡tero horizontal
            borde_puntos = np.array([
                [x_min, y_min, z_mean],
                [x_max, y_min, z_mean],
                [x_max, y_max, z_mean],
                [x_min, y_max, z_mean]
            ])
            
        else:
            # Plano genÃ©rico: usar lÃ­mites del segmento
            min_vals = np.min(puntos_segmento, axis=0)
            max_vals = np.max(puntos_segmento, axis=0)
            
            borde_puntos = np.array([
                [min_vals[0], min_vals[1], min_vals[2]],
                [max_vals[0], min_vals[1], min_vals[2]],
                [max_vals[0], max_vals[1], max_vals[2]],
                [min_vals[0], max_vals[1], max_vals[2]]
            ])
        
        bordes.append(borde_puntos)
        bordesIndx.append(seg_id)
    
    return bordes, bordesIndx
