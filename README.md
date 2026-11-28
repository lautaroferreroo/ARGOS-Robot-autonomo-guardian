# ARGOS A1 FR — Robot Autónomo de Patrullaje y Monitoreo Ambiental

**ARGOS** (*Autónomo de Reconocimiento y Guardia con Orugas y Sensores*) es un robot sobre orugas basado en **Arduino UNO**, diseñado y construido como proyecto final de 5.º año de la orientación Informática (ICES — Sunchales, Santa Fe, Argentina).

Combina navegación reactiva por radar ultrasónico, grabación y repetición de recorridos a lazo cerrado mediante unidad inercial (IMU), detección temprana de gases y monitoreo remoto en tiempo real desde una consola web con **gemelo digital 3D**.

---

## Características Principales

* **Control Manual y Telemetría WebSerial:** Comunicación inalámbrica vía Bluetooth **HC-06 (9600 baudios)** directamente desde Google Chrome o Microsoft Edge sin instalar software adicional, utilizando la API **Web Serial**.
* **Gemelo Digital 3D en Tiempo Real:** Interfaz web desarrollada en HTML5, JavaScript y **Three.js** que replica la inclinación (*pitch*, *roll*, *yaw*), el barrido del radar, el estado del LED RGB y las alertas visuales del robot físico.
* **Grabación y Repetición de Recorridos (Dead-Reckoning a Lazo Cerrado):** Permite grabar un trayecto manual y reproducirlo de forma autónoma con precisión angular menor a **1,5°**, compensando deriva mediante filtro **Madgwick (6-DOF)**, actualización de sesgo en reposo (**ZUPT**), aprendizaje automático de inercia (`coastK`) y almacenamiento no volátil de hasta **100 tramos en EEPROM**.
* **Patrulla Autónoma con Radar Adaptativo (180°):** Barrido ultrasónico mediante servomotor SG90 + HC-SR04 (45°–135° en avance para priorizar el frente y escaneo completo 0°–180° ante obstáculos para decidir el rumbo con mayor espacio libre).
* **Sistema de Alarma de Gas en 3 Niveles:** Monitoreo continuo con sensor **MQ-135** e histéresis por software (niveles Medio, Alto y Extremo), disparando alertas visuales en pantalla, sirena acústica en la PC (Web Audio API) y sirena física en el buzzer del robot.
* **Monitoreo Ambiental y Seguridad:** Lectura de temperatura y humedad (**DHT11** con planificación segura libre de pérdida de paquetes serie), detección de presencia (**PIR HC-SR501**) y freno automático ante obstáculos imprevistos durante la repetición de rutas.

---

## Arquitectura y Pinout (Arduino UNO + Motor Shield L298P)

| Módulo / Componente | Pines Arduino | Función |
| :--- | :--- | :--- |
| **Motor Izquierdo (Canal A)** | `D3` (PWM), `D12` (Dir) | Tracción oruga izquierda |
| **Motor Derecho (Canal B)** | `D11` (PWM), `D13` (Dir) | Tracción oruga derecha |
| **Bluetooth HC-06** | `D0` (RX), `D1` (TX) | Telemetría y comandos serie (9600 bps) |
| **IMU MPU-9250 (GY-9250)** | `A4` (SDA), `A5` (SCL) | Giróscopo y acelerómetro (bus I2C a 400 kHz) |
| **Radar Ultrasónico HC-SR04** | `D5` (TRIG), `D4` (ECHO) | Medición de distancia frontal/lateral |
| **Servomotor Radar SG90** | `D8` | Barrido horizontal de 0° a 180° |
| **Sensor de Gas MQ-135** | `A2` | Calidad de aire y detección de gases/humo |
| **Sensor DHT11** | `D2` | Temperatura y humedad ambiente |
| **Sensor PIR HC-SR501** | `D6` | Detección de movimiento |
| **Buzzer Activo 5V** | `D7` | Señalización sonora y sirena de alarma |
| **LED RGB (Cátodo Común)** | `D9` (R), `D10` (G), `A3` (B) | Indicador visual de estado |

> **Nota de hardware:** Si se utiliza un Arduino Motor Shield R3, los pines `D8` y `D9` corresponden originalmente a los frenos (`BRAKE`) de los canales A y B; deben aislarse para emplearlos con el servo y el LED RGB.

---

## Estructura del Proyecto

* `firmware/ARGOS_V7_5.ino`: Firmware completo en C++ para Arduino UNO (87 % de memoria Flash, 890 bytes de RAM global). Requiere la librería **DHT sensor library** de Adafruit.
* `web-console/ARGOS_V7_5.html`: Consola de control, radar 2D, panel de sensores y modelo 3D interactivo en un único archivo autocontenido.
* `Proyecto ARGOS A1 FR - Documentación Técnica.pdf`: Documentación técnica completa del proyecto (esquemáticos, lista de materiales, diseño 3D, matriz de pruebas y resultados de simulación).

---

## Decisiones de Ingeniería y Metodología

El desarrollo evolucionó a través de múltiples iteraciones: desde las primeras versiones (V1 a V5.3) enfocadas en validar cada periférico de forma aislada, hasta la arquitectura final V7.5. Debido a las restricciones de memoria del ATmega328P (2 KB de RAM) y la ausencia de encoders ópticos en el chasis, se descartó el mapeo SLAM tradicional en favor de un control direccional basado en giróscopo con calibración de escala en EEPROM (tecla `Q`). Para el ajuste matemático del filtro inercial, las simulaciones de deriva y el desarrollo de la interfaz 3D se empleó asistencia de IA (Claude), validando y calibrando cada parámetro sobre el hardware físico.

---

## Autores

* **Lautaro Ferrero** — Arquitectura de software, firmware, control inercial y telemetría.
* **Bautista Re** — Diseño 3D de carcasa, integración electrónica, cableado y ensamblado mecánico.
