# Robot Balancín y Seguidor de Línea (ESP32)

Robot de dos ruedas auto-equilibrado (*self-balancing robot*) con capacidad de seguimiento de línea y control remoto vía Bluetooth desde una aplicación en **MIT App Inventor**.

---

## Características

- **Equilibrio dinámico (200 Hz):** Filtro complementario ($\alpha = 0.98$, $\Delta t = 5\text{ ms}$) combinando giroscopio y acelerómetro del MPU6050.
- **Control en cascada (3 lazos PID):**
  - `P1` — **Equilibrio** (lazo interno a 200 Hz).
  - `P2` — **Velocidad** (lazo externo a 50 Hz con encoders en cuadratura).
  - `P3` — **Dirección / Línea** (seguidor de línea con 3 sensores IR).
- **Sintonización en vivo:** Modificación de `Kp`, `Ki` y `Kd` en tiempo real mediante Bluetooth sin recompilar.
- **Protecciones de seguridad:** Corte automático de motores si la inclinación supera los $\pm 45^\circ$ (`ANGULO_MAX_CAIDA`) o al activar el botón de parada de emergencia (`STOP`).
- **Bus I2C reforzado:** Velocidad ajustada a `100 kHz` con *timeout* de `20 ms` para evitar bloqueos por ruido eléctrico de los motores.

---

## Hardware utilizado

- **ESP32**
- **IMU:** MPU6050 (dirección I2C `0x68`)
- **Driver de motores:** TB6612FNG
- **Motores:** 2 motores DC de 12 V con encoders
- **Sensores de línea:** 3 sensores IR analógicos

---

## Pinout (ESP32)

| Módulo / Función | Pin ESP32 | Descripción |
| :--- | :---: | :--- |
| **MPU6050 — SDA** | `GPIO 21` | Datos I2C |
| **MPU6050 — SCL** | `GPIO 22` | Reloj I2C (`100 kHz`) |
| **Motor Izq — PWM** | `GPIO 25` | `PWMA` |
| **Motor Izq — IN1** | `GPIO 27` | `AN1` |
| **Motor Izq — IN2** | `GPIO 26` | `AN2` |
| **Motor Der — PWM** | `GPIO 14` | `PWMB` |
| **Motor Der — IN1** | `GPIO 13` | `BN1` |
| **Motor Der — IN2** | `GPIO 4` | `BN2` |
| **Encoder Izq — A / B** | `GPIO 16` / `17` | Interrupción en `RISING` (A) |
| **Encoder Der — A / B** | `GPIO 18` / `19` | Interrupción en `RISING` (A) |
| **IR Izquierdo** | `GPIO 32` | Entrada analógica (`A01`) |
| **IR Centro** | `GPIO 34` | Entrada analógica (`A02`) |
| **IR Derecho** | `GPIO 36` | Entrada analógica (`A03` / VP) |

---

## Requisitos de software y librerías

- **Arduino IDE** (con soporte para placas **ESP32**).
- Librerías incluidas en el sketch:
  - `Wire.h` (integrada)
  - `BluetoothSerial.h` (integrada en el core ESP32)
  - `I2Cdev.h`
  - `MPU6050.h`

---

## Calibración inicial

- **`OFFSET_ANGULO`** (actual: `-3.5`): Ángulo que marca el robot cuando está quieto en su punto exacto de equilibrio.
- **`UMBRAL_IR`** (actual: `2250`): Punto medio entre la lectura analógica de blanco (~`1430`) y negro (~`3120`).
- **`FACTOR_MOTOR_DER`** (actual: `1.0`): Factor de compensación si un motor gira ligeramente más lento que el otro.

---

## Protocolo Bluetooth (`Robot_Balancin_Grupo2`)

Todos los comandos enviados desde la app deben terminar con salto de línea (`\n`).

### Comandos de control

| Comando | Acción |
| :--- | :--- |
| `S` o `E:1` | Parada de emergencia (`STOP`) y reseteo de integrales |
| `R` o `E:0` | Rearmar sistema y reseteo de integrales |
| `M:0` | Modo **MANUAL** |
| `M:1` | Modo **AUTÓNOMO** (seguidor de línea) |
| `F` / `B` | Avanzar (`+15.0`) / Retroceder (`-15.0`) en modo manual |
| `I` / `D` | Girar a la izquierda (`-40.0`) / derecha (`+40.0`) |
| `Q` | Detener movimiento manual (velocidad y giro en `0`) |
| `P1:kp,ki,kd` | Actualiza PID de **Equilibrio** |
| `P2:kp,ki,kd` | Actualiza PID de **Velocidad** |
| `P3:kp,ki,kd` | Actualiza PID de **Línea / Dirección** |

### Telemetría enviada (10 Hz)

La ESP32 envía una cadena separada por comas terminada en `\n`:
MODO,ANGULO,ERROR_LINEA
