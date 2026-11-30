# Calibrador Drone — Guía rápida del proyecto

Plataforma de pruebas para un cuadricóptero (base: Mario Aguilera Ruiz, CICESE 2024).
Desde una PC se controla el dron (armar, throttle, roll/pitch/yaw de referencia y PID de roll) y se ven en vivo los ángulos que reporta la controladora de vuelo. Opcionalmente, una 2ª PC muestra el dron en 3D.

---

## 1. Arquitectura en 30 segundos

```
 PC 1 (interfaz2.py)                                         Dron
 ┌───────────────┐  USB serial   ┌──────────────┐  ESP-NOW  ┌──────────────┐ UART2 (MSP) ┌──────────────────┐
 │ GUI Tkinter   │ ────────────► │ ESP32 "PC"   │ ────────► │ ESP32 "DRON" │ ──────────► │ Controladora de  │
 │ + gráficas    │ ◄──────────── │ FIN_ESP_PC   │ ◄──────── │ FIN_ESP_DRON │ ◄────────── │ vuelo (MultiWii/ │
 └───────────────┘               └──────────────┘           │              │ PWM 50 Hz   │ Betaflight MSP)  │
                                                            └──────┬───────┘ ──────────► └──────────────────┘
                                                                   │ ESP-NOW (mismo paquete, a todos los peers)
 PC 2 (drone_3d_viewer.py)   USB serial   ┌───────────────┐        │
 visor 3D                  ◄───────────── │ ESP32 "VISOR" │ ◄──────┘
                                          │ FIN_ESP_VISOR │
                                          └───────────────┘
 (Alternativa al ESP visor: interfaz2.py reenvía por UDP:5005 si PC2_IP != "")
```

## 2. Archivos

| Archivo | Qué es | ¿Se usa? |
|---|---|---|
| `FIN_ESP_DRON.ino` | Firmware ESP32 montada en el dron. Recibe comandos por ESP-NOW, genera PWM, habla MSP con la controladora, manda ángulos. | **SÍ (actual)** |
| `FIN_ESP_PC.ino` | Firmware ESP32 conectada por USB a la PC 1. Puente Serial ⇄ ESP-NOW. | **SÍ (actual)** |
| `FIN_ESP_VISOR.ino` | Firmware de la 3ª ESP32 (PC 2). Solo escucha ESP-NOW e imprime `roll,pitch,yaw`. | **SÍ (actual)** |
| `interfaz2.py` | GUI principal (tema oscuro, gráficas, CSV, simulador, paro de emergencia, yaw, UDP). | **SÍ (actual)** |
| `drone_3d_viewer.py` | Visor 3D (solo tkinter). Fuentes: Demo / UDP / Serial. | **SÍ (PC 2)** |
| `esp32_drone.ino`, `esp32_pc.ino` | Versiones originales (core ESP32 1.0.6, sin yaw, MAC broadcast). | Legado |
| `interface.py` | GUI original (sin yaw, protocolo de 7 campos). | Legado |

> Regla: **edita los `FIN_*.ino` e `interfaz2.py`**. Los otros son referencia.

## 3. Protocolos (lo que NO debes romper)

### 3.1 PC → ESP-PC (serial 115200, texto, una línea)
```
arm,throttle,roll_d,pitch_d,P,I,D,yaw_cmd\n
```
- `yaw_cmd` es opcional (si faltan, `FIN_ESP_PC` pone 0) → compatible con `interface.py`.
- Lo genera `SerialLink.write()` en `interfaz2.py:119`.
- Lo parsea `loop()` de `FIN_ESP_PC.ino` (busca comas con `indexOf`).

### 3.2 ESP-PC / ESP-VISOR → PC (serial)
```
roll,pitch,yaw\n     (roll/pitch en grados con 1 decimal, yaw en grados enteros)
```
El dron manda roll/pitch en **décimas de grado** (formato MSP); las ESP del lado PC dividen entre 10.

### 3.3 ESP-NOW: `struct esp_now_msg` (11 × int16 = 22 bytes)
```
roll, pitch, yaw, arm, thr, rolld, pitchd, p_roll, i_roll, d_roll, yawd
```
**Está copiado idéntico en los 3 `FIN_*.ino`.** Si agregas/quitas un campo, cámbialo en los tres (los receptores descartan paquetes más cortos que `sizeof`).
Se usa el mismo struct en ambos sentidos: PC→dron llena comandos; dron→PC llena solo roll/pitch/yaw.

### 3.4 ESP-DRON → Controladora (MSP v1 por UART2, GPIO16 RX / GPIO17 TX, 115200)
- `MSP_ATTITUDE (108)` cada **60 ms** → lee roll/pitch/yaw (`readMSP_attitude`, bytes 6–11, little endian).
- `MSP_SET_PID (202)` cada **500 ms** → escribe 30 bytes de `PIDitems[]`; solo `[0..2]` (P/I/D de roll) vienen de la GUI.
- `readMSP_pid` / `MSP_pid (112)` / `PIDitems2` existen pero **no se usan**.

### 3.5 ESP-DRON → Controladora (PWM, 50 Hz, 12 bits; 205 ≈ 1 ms, 410 ≈ 2 ms)
| Canal | Pin | Fórmula |
|---|---|---|
| Roll | 27 | `(rolld+50)*205/100+205` (rolld −50..50) |
| Pitch | 26 | igual con pitchd |
| Throttle | 25 | `thr*205/100+205` (thr 0..100) |
| Yaw | 33 | igual que roll con yawd, limitado a ±50 (0 → 307 neutro) |
| Arm | 32 | 410 si arm==1, si no 205 |

### 3.6 UDP (opcional)
`interfaz2.py` envía `roll,pitch,yaw` a `PC2_IP:5005` (`interfaz2.py:57`, envío en `:602`). Desactivado con `PC2_IP = ""`. El visor escucha en `UDP_PORT = 5005`.

## 4. Configuración que normalmente hay que tocar

| Qué | Dónde |
|---|---|
| MAC de la ESP-PC (destino desde el dron) | `FIN_ESP_DRON.ino` → `esp32_pc_mac[]` |
| MAC de la ESP-VISOR (`{0,...}` = desactivado) | `FIN_ESP_DRON.ino` → `esp32_visor_mac[]` |
| MAC de la ESP-DRON | `FIN_ESP_PC.ino` → `esp32_dron_mac[]` |
| PID por defecto que se carga a la controladora | `FIN_ESP_DRON.ino` → `PIDitems[30]` |
| Periodos (60 ms attitude, 500 ms PID, 100 ms envío PC→dron) | `loop()` de cada `.ino` |
| Límites GUI: `THROTTLE_MAX=60`, `ANGLE_MAX=50`, `PID_MAX=200`, `YAW_CMD_MAX=50`, `PID_DEFAULTS=(22,20,30)` | `interfaz2.py:44-54` |
| Refresco gráfica 50 ms, keep-alive 200 ms, 200 muestras | `interfaz2.py:47-49` |
| IP de la 2ª PC para UDP | `interfaz2.py:57` (`PC2_IP`) |

Para saber la MAC de una placa: `FIN_ESP_VISOR` la imprime al arrancar; para las otras, `Serial.println(WiFi.macAddress());` en `setup()`.

## 5. `interfaz2.py` — mapa del código

- `SerialLink` (`:79`): abre puerto, hilo lector → `queue`, `write()`, y **modo SIMULADOR** (`_sim_loop`, puerto `"SIMULADOR"`) para probar sin hardware.
- `App` (`:180`): construye paneles (`_build_connection`, `_build_control`, `_build_pid`, `_build_logging`, `_build_readouts`, `_build_plot`, `_build_statusbar`).
- Bucles con `root.after`: `_poll` (`:575`, vacía la cola, grafica, CSV, UDP), `_keepalive` (`:626`, reenvía el comando actual), `_update_rate`.
- Seguridad: `toggle_arm` (`:493`, pide confirmación), `emergency_stop` (`:510`) con **Esc** o **Espacio**.
- CSV: columnas `time, roll, pitch, rolld, pitchd, arm, throttle, P, I, D, yaw, yawd` (`:563`).

Dependencias: `pip install pyserial matplotlib` (tkinter viene con Python). Ejecutar: `python interfaz2.py`.

## 6. Firmware — cómo compilar

- Arduino IDE / arduino-cli con **ESP32 Arduino core 3.x** (usa `ledcAttach(pin,…)`, `ledcWrite(pin,…)` y el callback `OnDataRecv(const esp_now_recv_info_t*, …)`). Con core 2.x/1.x **no compila** — para eso están los `esp32_*.ino` legado.
- Cada `.ino` es un sketch independiente (ponlo en una carpeta con el mismo nombre).

## 7. Recetas rápidas de cambios

- **Subir el throttle máximo en GUI:** `THROTTLE_MAX` en `interfaz2.py`. (El firmware ya acepta 0..100.)
- **Mandar un campo nuevo PC→dron:** (1) añadirlo al `msg` de `SerialLink.write`; (2) parsearlo en `FIN_ESP_PC.ino` `loop()`; (3) añadirlo al struct en **los 3** `.ino`; (4) copiarlo en `msg` antes de `enviar()`; (5) usarlo en `OnDataRecv` de `FIN_ESP_DRON.ino`.
- **Controlar PID de pitch/yaw:** los índices de `PIDitems` son tripletas P,I,D por eje en orden MultiWii (0–2 roll, 3–5 pitch, 6–8 yaw, …). Hoy solo se sobreescriben 0–2.
- **Cambiar frecuencia de telemetría:** `elapsedTime>=60` en `FIN_ESP_DRON.ino` (ojo: hay `delay(10)` ×2 dentro).
- **Probar la GUI sin hardware:** elegir puerto `SIMULADOR`.
- **Probar el visor sin nada:** fuente `Demo` en `drone_3d_viewer.py`.

## 8. Trampas conocidas

- Si las MAC no coinciden, ESP-NOW falla en silencio (solo sale "Error al agregar el peer" si la MAC es inválida). Primero revisa MACs.
- Todas las ESP deben estar en el mismo canal WiFi (`peer.channel = 0` = canal actual; en modo STA sin conectar todas quedan en el mismo por defecto).
- `FIN_ESP_DRON` imprime por `Serial` cada paquete recibido (`arm,thr,rolld,pitchd,P,I,D,yawd`) — útil para depurar con el dron por USB.
- El checksum de `setPID` se calcula sobre los 30 bytes de `PIDitems` (ya corregido respecto al original).
- `readMSP_attitude` asume que la respuesta llega completa en 10 ms y no valida cabecera/checksum.
- Los callbacks de ESP-NOW escriben variables globales sin `volatile`/mutex; en la práctica funciona, pero tenlo en cuenta.
- El dron está **armado** cuando `arm==1`: prueba siempre sin hélices primero y ten a mano Esc/Espacio.
