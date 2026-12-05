import math
import matplotlib.pyplot as plt

xs, ys, zs, elevs = [], [], [], []

with open("nube_3d.csv", "r", errors="ignore") as f:
    for line in f:
        line = line.strip()
        if not line.startswith("P,"):
            continue
        parts = line.split(",")
        if len(parts) != 4:
            continue
        try:
            elev = math.radians(float(parts[1]))   # Inclinacion del stepper (deg)
            azim = math.radians(float(parts[2]))   # Angulo del LIDAR (deg)
            dist = float(parts[3]) / 1000.0        # Convertir mm a metros
        except ValueError:
            continue

        if dist < 0.1 or dist > 6.0:
            continue

        # Conversion de coordenadas locales del plano 2D rotado en inclinacion (pitch)
        x_local = dist * math.cos(azim)
        y_local = dist * math.sin(azim)

        x = x_local * math.cos(elev)
        y = y_local
        z = x_local * math.sin(elev)

        xs.append(x)
        ys.append(y)
        zs.append(z)
        elevs.append(float(parts[1]))

print(f"Puntos cargados: {len(xs)}")

fig = plt.figure(figsize=(9, 7))
ax = fig.add_subplot(111, projection="3d")
sc = ax.scatter(xs, ys, zs, c=elevs, cmap="viridis", s=12)
plt.colorbar(sc, label="Inclinacion del Stepper (deg)")
ax.set_xlabel("X (m)")
ax.set_ylabel("Y (m)")
ax.set_zlabel("Z (m)")
ax.set_title("Nube de Puntos 3D - RPLIDAR A1M8 + STM32")
plt.tight_layout()
plt.show()
