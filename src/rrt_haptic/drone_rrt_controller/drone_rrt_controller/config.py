"""
Archivo de configuraciÃ³n para el sistema RRT
Modifica estos parÃ¡metros segÃºn tus necesidades
"""

# ============================================================
# CONFIGURACIÃ“N DE PROCESAMIENTO LIDAR
# ============================================================

# Umbrales para segmentaciÃ³n de planos
# Valores mÃ¡s pequeÃ±os = segmentaciÃ³n mÃ¡s fina
# Valores mÃ¡s grandes = menos segmentos
UMBRALES_SEGMENTACION = {
    'umbral_x': 0.2,
    'umbral_y': 0.2,
    'umbral_z': 0.2
}

# Profundidad mÃ¡xima para filtrado de puntos LIDAR (metros)
MAX_PROFUNDIDAD_LIDAR = 10.0

# ============================================================
# CONFIGURACIÃ“N DEL ALGORITMO RRT
# ============================================================

# ParÃ¡metros del Ã¡rbol RRT
RRT_CONFIG = {
    'seedsPerAxis': 7,              # Densidad de semillas (3-10 recomendado)
    'stepSize': 0.3,                # TamaÃ±o del paso de expansiÃ³n (metros)
    'goalBias': 0.1,                # Probabilidad de sesgo hacia objetivo (0-1)
    'maxIterations': 2000,          # NÃºmero mÃ¡ximo de iteraciones
}

# CÃ¡lculo automÃ¡tico de treesMax
RRT_CONFIG['treesMax'] = RRT_CONFIG['seedsPerAxis']**3 * 3 + 2

# ============================================================
# CONFIGURACIÃ“N DE SEGURIDAD
# ============================================================

# MÃ¡rgenes de seguridad para evitar colisiones (metros)
MARGENES_SEGURIDAD = {
    'margen_general': 0.3,          # Margen general
    'margen_x': 0.2,                # Margen en direcciÃ³n X
    'margen_y': 0.2,                # Margen en direcciÃ³n Y
    'margen_z': 0.2,                # Margen en direcciÃ³n Z (altura)
}

# ============================================================
# CONFIGURACIÃ“N DE VELOCIDADES DEL DRONE
# ============================================================

# Velocidades de comando para el drone
VELOCIDADES_DRONE = {
    'Vx': 0.5,      # Velocidad en X (m/s) - adelante/atrÃ¡s
    'Vy': 0.01,     # Velocidad en Y (m/s) - izquierda/derecha
    'Vz': 0.0,      # Velocidad en Z (m/s) - arriba/abajo
    'w': 0.0        # Velocidad angular (rad/s) - rotaciÃ³n
}

# ============================================================
# CONFIGURACIÃ“N DE PREDICCIÃ“N DE TRAYECTORIA
# ============================================================

PREDICCION_CONFIG = {
    't_horizonte': 3.0,     # Horizonte de predicciÃ³n (segundos)
    'sampling': 0.1,        # PerÃ­odo de muestreo (segundos)
}

# ============================================================
# CONFIGURACIÃ“N DEL ESPACIO DE BÃšSQUEDA
# ============================================================

# LÃ­mites relativos a la posiciÃ³n del drone [x_min, x_max, y_min, y_max, z_min, z_max]
LIMITES_RELATIVOS = [0, 3, -0.8, 0.8, -0.5, 0.5]

# ============================================================
# CONFIGURACIÃ“N DE VISUALIZACIÃ“N
# ============================================================

VISUALIZACION_CONFIG = {
    'activar_graficacion': True,    # True para mostrar grÃ¡ficas, False para no mostrar
    'tamaÃ±o_figura': (12, 9),       # TamaÃ±o de la figura (ancho, alto) en pulgadas
    'alpha_obstaculos': 0.3,        # Transparencia de obstÃ¡culos (0-1)
    'alpha_puntos_lidar': 0.3,      # Transparencia de puntos LIDAR (0-1)
    'grosor_linea_path': 2,         # Grosor de lÃ­neas de camino
    'tamaÃ±o_marcador': 10,          # TamaÃ±o de marcadores de puntos
}

# ============================================================
# CONFIGURACIÃ“N DE ARCHIVOS
# ============================================================

ARCHIVOS_CONFIG = {
    'archivo_entrada': 'ventana1.pkl',      # Archivo con datos LIDAR
    'guardar_resultados': False,            # Guardar resultados en archivo
    'archivo_salida': 'resultados_rrt.pkl', # Archivo de salida
}

# ============================================================
# MODO DE DEPURACIÃ“N
# ============================================================

DEBUG_CONFIG = {
    'verbose': True,            # Imprimir informaciÃ³n detallada
    'medir_tiempos': True,      # Medir tiempos de ejecuciÃ³n
    'mostrar_estadisticas': True # Mostrar estadÃ­sticas del RRT
}

# ============================================================
# FUNCIONES AUXILIARES
# ============================================================

def get_velocidades_array():
    """Retorna array de velocidades en formato [Vx, Vy, Vz, w]"""
    import numpy as np
    return np.array([
        VELOCIDADES_DRONE['Vx'],
        VELOCIDADES_DRONE['Vy'],
        VELOCIDADES_DRONE['Vz'],
        VELOCIDADES_DRONE['w']
    ])

def get_umbrales_array():
    """Retorna array de umbrales en formato [umbral_x, umbral_y, umbral_z]"""
    import numpy as np
    return np.array([
        UMBRALES_SEGMENTACION['umbral_x'],
        UMBRALES_SEGMENTACION['umbral_y'],
        UMBRALES_SEGMENTACION['umbral_z']
    ])

def imprimir_configuracion():
    """Imprime la configuraciÃ³n actual del sistema"""
    print("=" * 60)
    print("CONFIGURACIÃ“N DEL SISTEMA RRT")
    print("=" * 60)
    print(f"\nRRT:")
    print(f"  - Seeds por eje: {RRT_CONFIG['seedsPerAxis']}")
    print(f"  - TamaÃ±o de paso: {RRT_CONFIG['stepSize']} m")
    print(f"  - Sesgo objetivo: {RRT_CONFIG['goalBias']}")
    print(f"  - Max iteraciones: {RRT_CONFIG['maxIterations']}")
    
    print(f"\nVelocidades del Drone:")
    print(f"  - Vx: {VELOCIDADES_DRONE['Vx']} m/s")
    print(f"  - Vy: {VELOCIDADES_DRONE['Vy']} m/s")
    print(f"  - Vz: {VELOCIDADES_DRONE['Vz']} m/s")
    print(f"  - w:  {VELOCIDADES_DRONE['w']} rad/s")
    
    print(f"\nPredicciÃ³n:")
    print(f"  - Horizonte: {PREDICCION_CONFIG['t_horizonte']} s")
    print(f"  - Sampling: {PREDICCION_CONFIG['sampling']} s")
    
    print(f"\nSeguridad:")
    print(f"  - Margen general: {MARGENES_SEGURIDAD['margen_general']} m")
    
    print("=" * 60)

if __name__ == "__main__":
    imprimir_configuracion()
