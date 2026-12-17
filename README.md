# Control proporcional de la altura de un ascensor a escala

Trabajo de Laboratorio N°2 de **Sistemas de Control Automático** (Ingeniería en Informática, Universidad Nacional de Avellaneda – UNDAV), 2do cuatrimestre de 2026.

Control proporcional (P) de la altura de la cabina de una maqueta de ascensor impresa en 3D, usando un Arduino UNO, un sensor ultrasónico HC-SR04 y un puente H L298N. Es la continuación del TL N°1, donde se implementó un control encendido-apagado (On/Off) sobre la misma maqueta.

**Integrantes:** Alvarez Morales Ornella, Bais Nahuel, Fernández Sánchez Blanca, López Camila Marisol, Pietrella Emma
**Docentes:** Caporaletti Guillermo Federico, Santari Alejandro

---

## Objetivo

Controlar la posición vertical de la cabina en dos pisos definidos, con una tolerancia de ±1,5 cm:

| Piso | Altura objetivo (desde la base) |
|---|---|
| Piso 1 | 4,5 cm |
| Piso 2 | 26,5 cm |

El usuario elige el piso con dos pulsadores y hay un tercer pulsador de parada de emergencia. La idea del control proporcional es que la potencia entregada al motor dependa del error de posición: cuanto más lejos está la cabina del piso, más rápido se mueve, y va frenando suavemente al acercarse. Así se busca evitar las oscilaciones y los sobrepasos que tenía el control On/Off del TL N°1.

---

## Sistema

- **Planta:** maqueta de ascensor impresa en 3D (≈35 cm de alto). La cabina se desplaza por rieles y está unida por un cable a un contrapeso trasero, pasando por una polea superior.
- **Variable controlada:** altura de la cabina respecto de la base.
- **Sensor:** HC-SR04 (ultrasónico) en la base, apuntando hacia la cabina.
- **Actuador:** motor DC.
- **Driver:** puente H L298N.
- **Controlador:** Arduino UNO.
- **Interfaz:** 3 pulsadores (piso 1, piso 2, emergencia).
- **Alimentación:** fuente de computadora/notebook de 12 V para el puente H y el motor (con 5 V el motor no tenía fuerza suficiente para moverse). El Arduino se alimenta por USB.

### Conexionado

| Elemento | Pin del Arduino |
|---|---|
| Puente H – ENA (velocidad, PWM) | 9 |
| Puente H – IN1 | 7 |
| Puente H – IN2 | 8 |
| HC-SR04 – TRIG | 12 |
| HC-SR04 – ECHO | 3 |
| Pulsador piso 1 | 4 |
| Pulsador piso 2 | 6 |
| Pulsador de emergencia | 13 |

Los pulsadores se conectan entre el pin y GND y usan la resistencia pull-up interna (se detectan en nivel bajo). El esquema de Tinkercad del informe es una representación del conexionado; en el montaje real se usó un módulo L298N en lugar del L293D de la simulación.

---

## Modelo y diseño del controlador

La altura se modeló como un sistema LTI con un integrador y un polo (la velocidad es de primer orden y la altura es su integral):

```
G(s) = β / ( s · (1 + τ·s) )      con β = 0,068 cm/(s·PWM) y τ = 0,33 s
```

Los parámetros se identificaron a partir de las mediciones del TL N°1. Como la planta es asimétrica (la gravedad favorece la bajada), se adoptó un valor promedio de β para ambos sentidos y el τ más lento, que es el caso más desfavorable.

Con ese modelo, un **Kp = 10 PWM/cm** da una respuesta sobreamortiguada (sin sobrevalor). Ese valor teórico no se pudo usar tal cual en la práctica por las alinealidades del sistema real (ver más abajo), por lo que el código implementa una variante con offset de PWM y ganancias distintas para subir y bajar, ajustadas experimentalmente.

---

## Funcionamiento del software (`Asensor_Proporcional_Final.ino`)

El programa no usa retardos bloqueantes. En cada vuelta del `loop()` se leen los pulsadores y, cada **100 ms** (controlado con `millis()`, respetando los ≈60 ms mínimos entre mediciones del HC-SR04), se ejecuta la rutina `irAPiso()`:

1. **Medir:** se mide la altura con el HC-SR04. Si no hay eco, la lectura se descarta (se informa `-1`) y se mantiene la acción de control anterior.
2. **Decidir:** se calcula el error `e = r − h`.
   - Si `|e| ≤ 1,5 cm` (zona muerta), el motor se detiene.
   - Si no, el PWM se calcula de forma proporcional al error y se limita a un rango distinto según el sentido de movimiento.
3. **Informar:** se envía por puerto serie (115200 baudios) el tiempo, la altura, el piso deseado, la acción de control `u`, el PWM aplicado y el estado (Detenido, Subiendo, Bajando o EMERGENCIA).

La **parada de emergencia** frena el motor de inmediato y deja al sistema bloqueado hasta reiniciar el Arduino.

### Parámetros utilizados

| Sentido | PWM mín. | PWM máx. | Kp [PWM/cm] |
|---|---|---|---|
| Subida | 180 (71 %) | 210 (82 %) | 1,25 |
| Bajada | 125 (49 %) | 165 (65 %) | 2,25 |

En este modo (`USAR_OFFSET = true`) el PWM es `PWM_MIN + Kp · (|e| − zona muerta)`, de modo que apenas el error supera la zona muerta el motor recibe una potencia suficiente para vencer la fricción estática. El código también incluye el modo P clásico (`PWM = Kp · e`), que se puede activar con `USAR_OFFSET = false`.

---

## Resultados

En las dos pruebas registradas la cabina se detuvo dentro de la tolerancia de ±1,5 cm:

| | Subida (piso 2) | Bajada (piso 1) |
|---|---|---|
| Altura inicial → final | 5,71 → 25,56 cm | 25,20 → 5,64 cm |
| Tiempo del trayecto | ≈ 2,1 s | ≈ 4,2 s |
| Error final | 0,94 cm | 1,14 cm |
| Tiempo de crecimiento (10–90 %) | 1,70 s | 2,38 s |
| Tiempo de asentamiento (±2 %) | 2,19 s | 3,9 s |
| Sobrevalor | 0 | 0 |

Se observó la reducción progresiva de velocidad al acercarse al piso y no hubo sobrepasos, como se esperaba del control proporcional. El detalle completo (tablas, gráficos y análisis) está en el informe del trabajo.

---

## Limitaciones: por qué el resultado no fue completamente satisfactorio

Aunque en las pruebas se cumplió la precisión pedida, **el desempeño no fue repetible** y no se pudo comparar bien con la simulación. La causa principal fueron las limitaciones de los componentes físicos:

- **Ruido e imprecisión del sensor HC-SR04:** al repetir un mismo viaje, el sensor no entregaba lecturas iguales para una misma posición, y la altura fluctuaba entre muestras consecutivas. Como `u` se calcula directamente a partir de la medición, ese ruido pasa al comando del motor: con un Kp de 10 PWM/cm, un error de lectura de 1 cm cambia el PWM en unas 10 unidades. Por eso cada viaje salía distinto del anterior.
- **Zona muerta del motor:** el motor no arranca por debajo de cierto PWM (fricción estática). Esto obliga a trabajar con un PWM mínimo y limita lo que realmente aporta la parte proporcional, que solo actúa en un rango de potencia acotado.
- **Fricciones mecánicas no lineales:** en las guías y en la transmisión de la maqueta impresa en 3D, que provocaron pequeñas pausas o desaceleraciones bruscas durante algunos trayectos.
- **Asimetría subida/bajada:** por la gravedad y el contrapeso, fue necesario usar Kp y rangos de PWM distintos para cada sentido, lo que se aparta del modelo simplificado y simétrico.
- **Alimentación:** las variaciones en la tensión de la fuente también afectaron la respuesta del motor.
- **Perturbaciones:** como el propio sistema ya presentaba variaciones entre viajes idénticos, no se pudo hacer un ensayo con perturbación externa controlada.

Tampoco se puede garantizar repetibilidad con solo dos pruebas registradas: los resultados son una muestra del comportamiento, no una caracterización estadística.

---

## Posibles mejoras

- Filtrar la medición del sensor (promedio de varias lecturas o filtro de mediana) antes de calcular el error.
- Usar un sensor más preciso, o un encoder en el eje de la polea.
- Compensar la zona muerta del motor de forma más sistemática, midiendo su umbral de arranque.
- Mejorar la mecánica (fricción en guías y transmisión) y estabilizar la alimentación.
- Repetir los ensayos varias veces para evaluar la repetibilidad.

---

## Cómo usarlo

1. Armar el circuito según la tabla de conexionado.
2. Abrir `Asensor_Proporcional_Final.ino` en el Arduino IDE y cargarlo en un Arduino UNO.
3. Abrir el monitor serie a 115200 baudios para ver los datos de cada muestra.
4. Presionar el pulsador de piso 1 o de piso 2 para mover la cabina. El pulsador de emergencia la detiene (para volver a operar hay que reiniciar el Arduino).

---
