# Escáner LIDAR 3D (IE-0624)

Sistema de mapeo espacial 3D basado en un **Arduino UNO Q (STM32U585)** programado en *bare-metal* (C a nivel de registros), un sensor **RPLIDAR A1M8** y un motor paso a paso controlado por un driver **DRV8825**.

El sistema ejecuta un barrido vertical automatizado en 5 ángulos de elevación (**0°, 22°, 45°, 67° y 90°**), captura 600 puntos válidos por plano mediante protocolo serial `SCAN` (`0xA5 0x20`) y reconstruye la nube de puntos tridimensional en Python.

## Hardware y Pinout

| Componente | Señal | Pin Arduino UNO Q | Pin STM32 | Notas |
| :--- | :--- | :--- | :--- | :--- |
| **RPLIDAR A1M8** | `TX` / `RX` | `D0` / `D1` | `PB7` / `PB6` | `USART1` a 115200 bps (`OVRDIS=1`) |
| **RPLIDAR A1M8** | `MOTOCTL` (PWM) | `D3` | `PB0` | `TIM3_CH3` a 25 kHz, 75% duty |
| **DRV8825** | `STEP` | `D4` | `PA12` | Paso completo (1.8°/paso) |
| **DRV8825** | `DIR` | `D5` | `PA11` | Dirección de giro |
| **DRV8825** | `RESET` / `SLEEP` | `3.3V` | — | Puenteados entre sí a 3.3 V |
| **Consola Linux** | `TX` / `RX` | `/dev/ttyHS1` | `PG7` / `PG8` | `LPUART1` a 115200 bps |

> **Alimentación:** El RPLIDAR se alimenta con **5 V** externos y el DRV8825 (`VMOT`) con **12 V** externos. Todas las tierras (**GND 5 V, GND 12 V y GND Arduino**) deben estar unidas en un punto común.

## Estructura del Proyecto

* `src/main.c`: Firmware *bare-metal* (inicialización RCC/PWR, PWM `TIM3`, `USART1`, `LPUART1`, control del stepper y máquina de estados del barrido).
* `Makefile` y `linker.ld`: Compilación con `arm-none-eabi-gcc` y flasheo vía `make flash`.
* `plot_3d.py`: Transformación de coordenadas polares/inclinación a cartesianas `(X, Y, Z)` y gráfica 3D interactiva con `matplotlib`.
* `nube_3d.csv`: Datos capturados en formato `P,<elevacion_deg>,<angulo_deg>,<distancia_mm>`.
* `comandos.txt`: Hoja rápida de comandos de operación.

## Uso

### 1. Abrir la terminal de captura (Terminal 1)
Ejecutar antes de iniciar el escaneo para ver los datos en vivo y guardarlos en `nube_3d.csv`:

    stdbuf -oL adb shell "sudo systemctl stop arduino-router 2>/dev/null; sudo fuser -k /dev/ttyHS1 2>/dev/null; sudo stty -F /dev/ttyHS1 115200 raw -echo && sudo cat /dev/ttyHS1" | stdbuf -oL tee ~/ie0624_lidar3d/nube_3d.csv

Cuando aparezca `END_SCAN`, presionar `Ctrl + C`.

### 2. Compilar y flashear el STM32 (Terminal 2)

    cd ~/ie0624_lidar3d
    make clean && make flash

### 3. Visualizar la nube de puntos 3D

    python3 plot_3d.py

### 4. Apagado seguro de la placa

    adb shell "sudo poweroff"

## Evidencias Visuales

En el siguiente link de Google Drive se puede ver como se realizó el montaje del sensor junto con los motores. Además se ven las pruebas físicas realizadas: https://drive.google.com/drive/folders/1oEtfi6R7tQHqI-pJaLuO40qVIzm89LN0?usp=sharing
