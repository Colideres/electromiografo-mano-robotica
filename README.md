# Electromiógrafo para el control de una mano robótica

**Curso:** Control 2
**Universidad Nacional de Piura (UNP)** — Facultad de Ciencias, Escuela Profesional de Ingeniería Electrónica y Telecomunicaciones

**Integrantes**

- Silva Reyes William Jesús
- Valdiviezo Antón Jery Josué

---

## 1. Descripción general del proyecto

El proyecto mide la señal electromiográfica (EMG) del antebrazo con tres electrodos de superficie y la usa para abrir y cerrar una mano robótica de cinco servomotores.

La cadena completa es:

1. **Adquisición:** electrodos sobre el músculo flexor del antebrazo.
2. **Acondicionamiento analógico:** amplificación, filtrado, rectificación y suavizado.
3. **Digitalización:** ADC de 12 bits de una tarjeta Nucleo-G474RE, muestreando a 2 kHz.
4. **Procesamiento en tiempo real:** filtro de media móvil, cálculo de MAV y RMS, y decisión de abrir o cerrar con dos umbrales (histéresis).
5. **Actuación:** dos salidas PWM de 50 Hz mueven los servos (pulgar por un lado, los otros cuatro dedos por otro).
6. **Análisis en PC:** una aplicación en MATLAB recibe la señal por el puerto serie, calcula su espectro con la FFT y compara un filtro FIR con uno IIR.

**Características de la señal**

| Parámetro | Valor |
|---|---|
| Amplitud en la piel | 0.1 a 5 mV |
| Ancho de banda útil | 20 a 500 Hz |
| Interferencia principal | 60 Hz (red eléctrica) |
| Frecuencia de muestreo | 2000 Hz (4 veces la frecuencia máxima) |

**Resultados medidos** (captura real de 20 s, ver `matlab/resultados/resumen.txt`)

| Parámetro | Reposo | Contracción |
|---|---|---|
| RMS | 33.4 mV | 167.0 mV |
| MAV | 29.7 mV | 118.5 mV |

- Frecuencia mediana: 85.9 Hz. Frecuencia media: 102.0 Hz.
- SNR (contracción respecto a reposo): 14.0 dB.

| Filtro de envolvente | FIR media móvil | IIR de 1er orden |
|---|---|---|
| Orden | 199 | 1 |
| Frecuencia de corte (−3 dB) | 4.43 Hz | 4.43 Hz |
| Atenuación a 60 Hz | > 100 dB (cero del filtro) | 22.6 dB |
| Retardo | 49.8 ms | 35.7 ms |
| SNR de la envolvente | 12.7 dB | 11.7 dB |
| Memoria | 200 muestras | 1 muestra |

La media móvil calculada en la Nucleo en tiempo real coincide con la de MATLAB con un error RMS de 0.05 mV.

![Señal en el tiempo](matlab/resultados/1_senal_tiempo.png)
![Espectro FFT](matlab/resultados/2_espectro_fft.png)
![FIR vs IIR](matlab/resultados/3_fir_vs_iir.png)

---

## 2. Hardware de acondicionamiento de señal

Alimentación simétrica de ±9 V con dos baterías. Los servos usan una fuente aparte, con la tierra unida a la del circuito.

| Etapa | Componentes | Función |
|---|---|---|
| Amplificador de instrumentación | AD620, RG = 2.2 kΩ | Ganancia ≈ 23.5; rechaza el ruido común a los dos electrodos |
| Ganancia | TL074 (A), 1 kΩ y 15 kΩ | Amplificador inversor, ganancia 15 |
| Pasa-altos | TL074 (B), 100 nF y 15 kΩ | Corte ≈ 106 Hz; quita la continua y reduce los 60 Hz |
| Rectificador de precisión | TL074 (C y D), 5 × 10 kΩ, 2 diodos | Rectificación de onda completa |
| Pasa-bajos | TL072 (A), 10 kΩ y 10 µF | Corte 1.6 Hz; entrega la envolvente |
| Inversor con ajuste | TL072 (B), 1 kΩ y potenciómetro de 20 kΩ | Ajusta la amplitud final |
| Protección del ADC | 1 kΩ y dos diodos a GND y 3.3 V | Limita la tensión que llega a la Nucleo |

La ganancia hasta la salida del pasa-altos es de aproximadamente 352 (51 dB).

El circuito entrega dos señales a la tarjeta:

- **A0:** la envolvente ya rectificada y suavizada por el circuito analógico.
- **A1:** la señal EMG cruda, desplazada a 1.65 V con un divisor (2 × 10 kΩ) y un condensador de acople de 10 µF, con un filtro antialias de 2.2 kΩ y 100 nF (corte 723 Hz) y sus dos diodos de protección. Con esta señal se hacen la FFT y los filtros digitales.

![Esquemático](docs/img/esquematico_kicad.png)

**Archivos**

- `hardware/proteus/EMG_Electromiografo_final.pdsprj`: esquemático y simulación (respuesta en frecuencia y transitoria).
- `hardware/kicad/EMG_esquematico.kicad_sch`: esquemático en KiCad.
- `hardware/kicad/EMG_mano_5servos.kicad_pcb`: placa de una cara, 100 × 98 mm, pensada para fabricarse por planchado. Incluye los reportes `DRC.rpt` y `ERC.rpt`.

![Placa, lado del cobre](docs/img/pcb_cobre.png)

---

## 3. Firmware

Proyecto de STM32CubeIDE para la **NUCLEO-G474RE**, en `firmware/EMG_Servo`. El código propio está en `Core/Src/main.c`.

**Pines**

| Pin | Uso |
|---|---|
| A0 (PA0) | Envolvente analógica |
| A1 (PA1) | Señal EMG cruda centrada en 1.65 V |
| D5 (PB4, TIM3_CH1) | PWM del servo del pulgar |
| D4 (PB5, TIM3_CH2) | PWM de los servos de los otros cuatro dedos |
| LPUART1 (USB del ST-LINK) | Puerto serie hacia la PC, 921600 baudios |
| Botón azul B1 | Repite la calibración |
| LED verde LD2 | Indica el estado |

**Funcionamiento**

- Un temporizador (TIM2) dispara el muestreo a **2 kHz**.
- La señal de A1 pasa por una **media móvil recursiva de 200 muestras** (100 ms). Esa ventana abarca 6 ciclos exactos de 60 Hz, así que anula la interferencia de la red y sus armónicos.
- Se calculan el **MAV** y el **RMS** de la señal.
- Al encender, y cada vez que se pulsa el botón azul, la tarjeta se **calibra durante 8 s**: 4 s con el brazo relajado y 4 s con el puño apretado. Con esos dos niveles fija los umbrales.
- La mano cierra cuando la señal supera el 35 % del recorrido entre reposo y contracción, y abre cuando baja del 15 %. Esa diferencia (histéresis) evita que tiemble.
- Los servos se mueven con una rampa suave para no producir picos de corriente.
- Por el puerto serie se envía texto a 100 Hz. Con el comando `B` cambia a tramas binarias de 9 bytes a 2 kHz (lo que usa MATLAB), con `T` vuelve a texto y con `C` recalibra.

---

## 4. Aplicación en PC

En `matlab/`:

| Archivo | Función |
|---|---|
| `emg_app.m` | Programa principal: adquiere y luego analiza |
| `emg_adquirir.m` | Lee la señal de la Nucleo por el puerto serie |
| `emg_analizar.m` | FFT, parámetros fisiológicos y comparación FIR / IIR |
| `emg_simular.m` | Genera una señal de prueba para usar el análisis sin la tarjeta |

En `matlab/resultados/` está una captura real (`captura.mat`), las tres figuras y el resumen numérico.

---

## 5. Requerimientos para reproducirlo

**Software utilizado**

| Programa | Versión |
|---|---|
| STM32CubeIDE | 2.3.0 |
| Paquete de firmware | STM32Cube FW_G4 V1.6.3 (HAL de STM32G4, incluido en `firmware/EMG_Servo/Drivers`) |
| MATLAB | R2026b |
| Proteus | 8 Professional |
| KiCad | 10.0 |

**Hardware**

- Tarjeta NUCLEO-G474RE y cable USB de datos.
- AD620, TL074, TL072, 4 diodos de señal para las protecciones y 2 para el rectificador.
- Resistencias, condensadores y potenciómetro según el esquemático.
- 3 electrodos de superficie con su cable.
- 2 baterías de 9 V.
- 5 servomotores y una fuente de 5 a 6 V para ellos.

**Pasos**

1. Armar el circuito según `hardware/kicad/EMG_esquematico.kicad_sch` (o fabricar la placa).
2. Conectar A0, A1, GND y 3V3 del circuito a la Nucleo, y las señales de los servos a D5 y D4.
3. En STM32CubeIDE, crear el proyecto a partir del archivo `firmware/EMG_Servo/EMG_Servo.ioc` (File > New > STM32 Project from an Existing STM32CubeMX Configuration File). Copiar encima la carpeta `Core` del repositorio, compilar y cargar.
4. Colocar los electrodos: dos sobre el músculo flexor del antebrazo y el de referencia cerca del codo o la muñeca.
5. Encender. Durante la calibración, mantener el brazo relajado 4 s y luego apretar el puño 4 s.
6. Para el análisis, abrir MATLAB en la carpeta `matlab/`, ejecutar `emg_app.m` (busca el puerto solo; si falla, escribir el nombre, por ejemplo "COM3", en la variable `PUERTO`).

**Seguridad:** el circuito se alimenta solo con baterías. Mientras los electrodos estén puestos, la laptop debe estar desconectada del cargador.

---

## Estructura del repositorio

```
├── README.md
├── hardware/
│   ├── proteus/        Esquemático y simulación
│   └── kicad/          Esquemático y PCB
├── firmware/
│   └── EMG_Servo/      Proyecto de STM32CubeIDE
├── matlab/             Aplicación en PC y resultados
└── docs/img/           Imágenes del README
```
