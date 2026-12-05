#!/usr/bin/env python3
"""
IE0624 - Grupo 09 - Visualizador de nube de puntos LIDAR.

Recibe las tramas del firmware STM32 por serial, las convierte a XYZ y las
grafica en 3D. Al cerrar guarda la nube en CSV.

Protocolo (little-endian):
  [AA][55][tilt_cdeg:i16][n:u16] n*{angle_q6:u16, dist_q2:u16} [xor:u8]
  [AA][56][codigo][codigo]                       (estado / error)

Uso (en la UNO Q, detener antes el router que ocupa /dev/ttyHS1):
  sudo systemctl stop arduino-router
  python3 lidar_viewer.py --port /dev/ttyHS1 --baud 115200
  python3 lidar_viewer.py --no-plot --out nube.csv      # solo grabar
  python3 lidar_viewer.py --view nube.csv               # graficar un CSV
"""
import argparse
import struct
import sys
from functools import reduce
from operator import xor

import numpy as np

MAX_PTS = 1024
ERRORES = {
    1: "El LIDAR no responde al GET_HEALTH (revisar TX/RX/alimentacion)",
    2: "El LIDAR reporta estado de error",
    3: "El LIDAR no inicio el escaneo",
    4: "Timeout: no llegan revoluciones completas",
}


def extraer(buf):
    """Extrae eventos completos de un bytearray, consumiendo lo procesado."""
    eventos = []
    while True:
        i = buf.find(b"\xAA")
        if i < 0:
            buf.clear()
            break
        if i > 0:
            del buf[:i]
        if len(buf) < 2:
            break
        tipo = buf[1]
        if tipo == 0x56:
            if len(buf) < 4:
                break
            if buf[2] == buf[3]:
                eventos.append(("status", buf[2]))
                del buf[:4]
            else:
                del buf[:1]
        elif tipo == 0x55:
            if len(buf) < 6:
                break
            tilt, n = struct.unpack_from("<hH", buf, 2)
            if n > MAX_PTS:
                del buf[:1]
                continue
            total = 6 + 4 * n + 1
            if len(buf) < total:
                break
            if reduce(xor, buf[2:total - 1], 0) == buf[total - 1]:
                arr = np.frombuffer(bytes(buf[6:6 + 4 * n]), dtype="<u2")
                eventos.append(("frame", tilt / 100.0, arr.reshape(-1, 2).astype(float)))
                del buf[:total]
            else:
                del buf[:1]
        else:
            del buf[:1]
    return eventos


def a_xyz(arr, tilt_deg, rmax_m):
    """(angle_q6, dist_q2) -> XYZ en metros. El eje de inclinacion es X."""
    ang = np.radians(arr[:, 0] / 64.0)
    r = arr[:, 1] / 4.0 / 1000.0
    ok = (r > 0.05) & (r <= rmax_m)
    ang, r = ang[ok], r[ok]
    x = r * np.cos(ang)
    y = -r * np.sin(ang)          # el RPLIDAR gira en sentido horario
    phi = np.radians(tilt_deg)
    return np.column_stack((x, y * np.cos(phi), y * np.sin(phi)))


def guardar(puntos, ruta):
    if not puntos:
        print("Sin puntos que guardar.")
        return
    nube = np.vstack(puntos)
    np.savetxt(ruta, nube, delimiter=",", header="x_m,y_m,z_m", comments="", fmt="%.4f")
    print(f"Guardados {len(nube)} puntos en {ruta}")


def preparar_figura():
    import matplotlib.pyplot as plt
    plt.ion()
    fig = plt.figure("Nube de puntos LIDAR")
    ax = fig.add_subplot(111, projection="3d")
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.set_zlabel("Z [m]")
    sc = ax.scatter([], [], [], s=2, c=[], cmap="viridis")
    return plt, fig, ax, sc


def dibujar(plt, ax, sc, nube):
    if len(nube) == 0:
        return
    sc._offsets3d = (nube[:, 0], nube[:, 1], nube[:, 2])
    sc.set_array(np.hypot(nube[:, 0], nube[:, 1]))
    sc.autoscale()
    lim = max(1.0, float(np.abs(nube).max()))
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_zlim(-lim, lim)
    plt.pause(0.001)


def modo_ver(ruta):
    nube = np.loadtxt(ruta, delimiter=",", skiprows=1)
    plt, fig, ax, sc = preparar_figura()
    dibujar(plt, ax, sc, nube)
    plt.ioff()
    plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyHS1")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", default="nube.csv")
    ap.add_argument("--keep", type=int, default=0, help="mostrar solo las ultimas N tramas (0 = todas)")
    ap.add_argument("--rmax", type=float, default=12.0, help="alcance maximo en metros")
    ap.add_argument("--no-plot", action="store_true", help="solo grabar, sin ventana")
    ap.add_argument("--view", metavar="CSV", help="graficar un CSV existente y salir")
    args = ap.parse_args()

    if args.view:
        modo_ver(args.view)
        return

    import serial  # pyserial
    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    ser.reset_input_buffer()

    if not args.no_plot:
        plt, fig, ax, sc = preparar_figura()

    buf = bytearray()
    tramas = []
    n_tramas = 0
    print(f"Escuchando {args.port} @ {args.baud}. Ctrl+C para terminar.")
    try:
        while True:
            datos = ser.read(max(1, ser.in_waiting))
            if datos:
                buf += datos
            for ev in extraer(buf):
                if ev[0] == "status":
                    print(f"[FW] error {ev[1]}: {ERRORES.get(ev[1], 'desconocido')}")
                    continue
                _, tilt, arr = ev
                xyz = a_xyz(arr, tilt, args.rmax)
                tramas.append(xyz)
                n_tramas += 1
                print(f"trama {n_tramas}: tilt={tilt:6.2f} deg, {len(xyz)} puntos")
                if not args.no_plot:
                    vis = tramas[-args.keep:] if args.keep > 0 else tramas
                    dibujar(plt, ax, sc, np.vstack(vis))
            if not args.no_plot and not plt.fignum_exists(fig.number):
                break
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        guardar(tramas, args.out)


if __name__ == "__main__":
    sys.exit(main())
