# Estado del arte

Revisión de trabajos relacionados para posicionar este proyecto en una publicación.
Referencias en BibTeX: [referencias.bib](referencias.bib).

> Búsqueda hecha en la web abierta (octubre 2026), revisando los artículos y el código de los
> trabajos más cercanos. **Antes de enviar un artículo, repetirla en Google Scholar, IEEE Xplore
> y Scopus** con términos como `KUKAVARPROXY`, `KUKA ROS 2`, `KR C4 ROS`, `OpenShowVar`.

## 1. Interfaces para controlar robots KUKA desde un PC

KUKA ofrece varias interfaces para el KR C4, casi todas con licencia de pago:

| Interfaz | Tipo | Licencia | Uso típico |
|---|---|---|---|
| **RSI** (Robot Sensor Interface) | Tiempo real, correcciones pequeñas cada ciclo (4–12 ms) | De pago | Control realimentado por sensores |
| **EKI** (Ethernet KRL Interface) | Mensajes XML desde un programa KRL | De pago | Intercambio de datos, streaming de puntos |
| **mxAutomation** | Bloques de función desde un PLC | De pago | Integración con PLC |
| **FRI** | Tiempo real | Solo LBR iiwa / Med | Control de impedancia |
| **KUKAVARPROXY (KVP)** | Lectura/escritura de variables KRL por TCP, desde Windows | Libre (IMTS, open source desde 2019) | Monitorización, comandos simples |

KVP no es tiempo real: corre en la parte Windows del controlador, con menor prioridad que
VxWorks, así que el retardo es estocástico [Arbo2020].

## 2. Trabajos relacionados

### JOpenShowVar — Sanfilippo et al. [Sanfilippo2014, Sanfilippo2015]
Cliente en Java, multiplataforma, para KVP. Primera publicación de esta línea; documenta el
protocolo y muestra aplicaciones (dispositivos de entrada, compensación de oleaje, soldadura).
Reconoce que solo permite aplicaciones de **tiempo real blando**. No incluye ROS ni
planificación de trayectorias.

**Relación:** nuestro `kvp_client.py` implementa el mismo protocolo (cabecera `msg_id` +
longitud, flag de lectura/escritura) con timeouts y reconexión.

### Comparación KVP vs RSI sobre ROS — Arbo et al. [Arbo2020]
**El trabajo más cercano.** IFAC World Congress 2020, NTNU.

- Robot **KR16 con KRC2** (ciclo de interpolación de 12 ms), **ROS 1** (Ubuntu 16.04).
- Paquete `kuka_kvp_hw_interface` (C++, BoostCrossCom [Njastad2016]): `joint_states`, un
  controlador de posición articular y servicios para leer/escribir variables.
- KRL: un bucle que hace `PTP` a **una única variable de destino** que el PC sobrescribe.
- Resultados:
  - Tiempo de respuesta (orden de 30° en A5 → movimiento detectado por una IMU, 5000
    repeticiones): RSI ≈ 50 ms; KVP 2–3 ciclos (24–36 ms) más lento, con colas de cientos de ms.
  - Retardo de seguimiento de una senoide en A3 (A = 0,2 rad, ω = 0,2 rad/s): RSI 120 ms;
    KVP sin `C_PTP` → movimiento a tirones (*stop-and-go*); KVP con `C_PTP` y override al
    30 % → ≈ 150 ms.
  - Cinemática inversa en lazo cerrado: con KVP se pierde la sincronización de forma
    intermitente; mejora ajustando el override automáticamente.
  - Pick & place combinando movimiento y gripper por variables globales.
- Conclusión: RSI es más fiable para control realimentado; KVP sirve para movimiento simple
  y herramientas, es más accesible y permite leer/escribir cualquier variable.
- **Explícitamente pendiente:** *"This has not been examined on the KRC4, but the tracking
  delay is expected to be lower."*

### Driver EKI de ROS-Industrial [ROSI-kuka-experimental]
`kuka_eki_hw_interface` (ROS 1): el PC envía posiciones articulares por EKI a un buffer del
controlador; el programa KRL hace `PTP ... C_PTP` al siguiente punto del buffer
(`$ADVANCE = 5`). Es decir, **la idea de encadenar puntos con aproximación ya existe**, pero
**requiere la licencia EKI** y es ROS 1. Funciona como `ros_control` a frecuencia fija (sin
noción de trayectoria completa).

### Driver RSI de ROS-Industrial y kroshu/kuka_drivers [ROSI-kuka-experimental, kroshu-drivers]
`kuka_rsi_hw_interface` (ROS 1) y `kuka_drivers` (ROS 2, Humble/Jazzy) son las referencias
actuales para ROS. Requieren **RSI** (o EKI / mxAutomation en versiones recientes) y un PC con
kernel de tiempo real. `kroshu/kuka_robot_descriptions` aporta los URDF y la configuración de
MoveIt 2 que usa este proyecto. MoveIt Pro (PickNik) soporta KR C4/C5 también con RSI.

### Proyectos sin publicación
- **KukaRosOpenCommunication** [Kahveci-KROC]: ROS 1 + MoveIt con KVP en KR C4. Sin
  evaluación ni artículo. Usado en una tesis de máster en KTH [KTH-thesis] con rosbridge.
- **kukavarproxy-msg-format**, **py-openshowvar**: clientes del protocolo en C++/Python.

### Robótica educativa de bajo coste
Motivación compartida (acceso a robots industriales en docencia), pero con otros enfoques:
laboratorio remoto con UR5 [Remotelab2024], brazo impreso en 3D con ROS 2 y MoveIt 2
[GARM2025]. Ninguno reaprovecha un robot industrial existente sin licencias.

### ROS 2 con otros KUKA
**LBR-Stack** [Huber2024] integra FRI con ROS 2 para LBR iiwa/Med (JOSS). Es tiempo real y
no aplica al KR C4.

## 3. Comparativa

| | JOpenShowVar | Arbo 2020 | Driver EKI | kuka_drivers | **Este trabajo** |
|---|---|---|---|---|---|
| Licencia KUKA de pago | No | No | **EKI** | **RSI** | No |
| ROS | — | ROS 1 | ROS 1 | ROS 2 | **ROS 2 Jazzy** |
| MoveIt | — | (ros_control) | (ros_control) | MoveIt 2 | **MoveIt 2** |
| Controlador evaluado | KR C2/C4 | **KRC2** | KR C4 | KR C4/C5 | **KR C4** |
| Comando | variables | 1 destino sobrescrito | buffer EKI + `C_PTP` | tiempo real | **cola circular con secuencia + `C_PTP`** |
| Nivel | variable | punto | punto (frecuencia fija) | punto (tiempo real) | **trayectoria completa** (`FollowJointTrajectory`) |
| Simplificación de trayectoria | — | — | — | — | **RDP articular** |
| Parada exacta al final | — | — | — | — | **sí** (`COM_LAST`) |
| Detección de reinicio del KRL | — | — | — | — | **sí** (`COM_GEN`) |
| Validación previa y seguridad | — | — | — | parcial | **modo, programa, límites, saltos** |
| Escena de colisión | — | — | — | MoveIt | **MoveIt** |
| Tests / simulador | — | — | — | sí | **sí** |
| Publicado | sí | sí | no | no | — |

## 4. Aportación propuesta

1. **Primera integración publicada de ROS 2 + MoveIt 2 con KVP**: controlar un KR C4 sin
   licencias RSI/EKI con herramientas actuales (ROS 1 llegó al final de su vida en 2025).
2. **Evaluación en KR C4**, que Arbo et al. dejan pendiente: latencia de KVP, tiempo de
   respuesta y seguimiento, replicando su metodología para que sea comparable.
3. **Protocolo de cola circular sobre variables globales** (`COM_BUF`, `COM_WR`, `COM_RD`,
   `COM_LAST`, `COM_GEN`): movimiento continuo con `C_PTP` como el driver EKI, pero sin su
   licencia, con parada exacta al final y robusto a reinicios del programa KRL.
4. **Interfaz a nivel de trayectoria** con simplificación RDP en espacio articular
   (parametrizada por longitud de arco) y verificación de llegada.
5. **Seguridad por capas** y herramientas reproducibles (simulador, tests, CI), orientado a
   laboratorios docentes.

**Lo que no es nuevo** y hay que citar: el protocolo KVP [Sanfilippo2015], el control de KUKA
desde ROS con KVP [Arbo2020] y el encadenado con `C_PTP` [Arbo2020, ROSI-kuka-experimental].

## 5. Experimentos para el artículo

Medidos con [tools/benchmark.py](../tools/benchmark.py) (ver su ayuda):

| Experimento | Comando | Comparable con |
|---|---|---|
| Latencia de lectura/escritura KVP | `latency` | Eriksen 2017 (KRC2: ~3 ms) |
| Tiempo de respuesta | `response` | Arbo 2020, Tabla 1 |
| Senoide en A3 | `sine` | Arbo 2020, Fig. 5–6 |
| Tiempo de ciclo y desviación, `single` vs `stream` | `path` | — (nuevo) |
| Repetibilidad final | `repeat` | — |

Variables a barrer: protocolo (`single`/`stream`), `$APO.CPTP`, override.

**Diferencia metodológica a explicar:** Arbo envía el destino punto a punto en tiempo real;
aquí se envía la trayectoria completa y la velocidad la fija el robot (`VEL_PTP` × override).
Por eso en la senoide se mide sobre todo la **desviación geométrica** y la duración, además del
desfase temporal.

## 6. Posibles destinos

- **Ingenius** (Universidad Politécnica Salesiana), revista de la propia institución.
- **RIAI** — Revista Iberoamericana de Automática e Informática Industrial.
- Congresos IEEE regionales: **ETCM**, **ANDESCON**, **LARS/SBR**.
- **IFAC** (mismo foro que Arbo 2020).
- **JOSS** para el software, como publicación complementaria.
