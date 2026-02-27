import mmap
import time
import struct
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# --- CONFIGURACIÓN (Debe ser IDÉNTICA al C++) ---
SHM_NAME = "/drone_points_shm"
MAX_POINTS = 10000

# Estructura del Header en C++:
# uint64_t sequence_id (8 bytes)
# uint64_t timestamp   (8 bytes)
# uint32_t point_count (4 bytes)
# Total offset hasta los datos = 20 bytes
HEADER_SIZE = 20 
FLOAT_SIZE = 4
TOTAL_SIZE = HEADER_SIZE + (MAX_POINTS * 3 * FLOAT_SIZE)

class ShmReader:
    def __init__(self):
        self.f = None
        self.mem = None
        self.last_seq = 0
        
        print("⏳ Buscando memoria compartida...")
        while True:
            try:
                # En Ubuntu/Linux, shm_open crea archivos en /dev/shm
                self.f = open(f'/dev/shm{SHM_NAME}', 'r+b')
                self.mem = mmap.mmap(self.f.fileno(), TOTAL_SIZE)
                print("✅ ¡Conectado a la memoria del dron!")
                break
            except FileNotFoundError:
                print("❌ No encuentro la memoria. ¿Está corriendo el nodo C++?")
                time.sleep(1)

    def read_points(self):
        # 1. Leer Header
        self.mem.seek(0)
        # 'Q' = unsigned long long (8), 'I' = unsigned int (4)
        # Usamos orden nativo
        header_bytes = self.mem.read(HEADER_SIZE)
        seq_id, timestamp, count = struct.unpack('QQI', header_bytes)

        # 2. Verificar si hay dato nuevo
        if seq_id == self.last_seq or count == 0:
            return None 

        self.last_seq = seq_id

        # 3. Leer Puntos (Zero-Copy)
        # Saltamos el header y leemos directo del buffer de memoria
        raw_data = np.frombuffer(self.mem, dtype=np.float32, count=count*3, offset=HEADER_SIZE)
        
        # Reorganizar array plano [x,y,z,x,y,z...] a matriz (N, 3)
        return raw_data.reshape((-1, 3))

# --- VISUALIZACIÓN ---
print("Iniciando Gráfico...")
reader = ShmReader()

fig = plt.figure(figsize=(8, 8))
ax = fig.add_subplot(111, projection='3d')

# Ajusta estos límites al tamaño de tu mundo en Gazebo
ax.set_xlim(-5, 5)
ax.set_ylim(-5, 5)
ax.set_zlim(0, 5)
ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.set_zlabel('Z')
ax.set_title('Nube de Puntos vía Shared Memory')

# Creamos un objeto scatter vacío
scat = ax.scatter([], [], [], s=2, c='r')

def update(frame):
    points = reader.read_points()
    
    if points is not None:
        # Puntos: [X, Y, Z]
        # Truco: Matplotlib es lento. Si hay >1000 puntos, dibujamos 1 de cada 5
        # para que no se congele la pantalla.
        step = 1 if len(points) < 1000 else 5
        sample = points[::step]
        
        # Actualizar gráfico
        scat._offsets3d = (sample[:, 0], sample[:, 1], sample[:, 2])
        
        # Color dinámico basado en altura Z
        # scat.set_array(sample[:, 2]) 
        
    return scat,

# Intervalo de 50ms = 20 FPS
ani = FuncAnimation(fig, update, interval=50, blit=False)
plt.show()