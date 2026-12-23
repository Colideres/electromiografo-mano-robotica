/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

ADC_HandleTypeDef hadc1;

TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
// Electromiografo para mover una mano robotica - Control 2 - UNP
// Silva Reyes William Jesus / Valdiviezo Anton Jery Josue
//
// Que pin es cada cosa en la Nucleo-G474RE:
//   A1 (PA1) -> entra la senal EMG cruda. Viene montada sobre 1.65 V para que el ADC
//               la pueda leer completa (el ADC solo lee de 0 a 3.3 V).
//   A0 (PA0) -> entra la envolvente que ya saca el circuito analogico.
//   D5 (PB4) -> PWM del servo del pulgar.
//   D4 (PB5) -> PWM de los servos de los otros cuatro dedos.
//   El USB del ST-LINK tambien es el puerto serie (921600 baudios) para la PC.
//
// La idea del programa:
//   Un timer interrumpe 2000 veces por segundo. En cada interrupcion leemos A1 y A0,
//   le quitamos la continua a la senal cruda, la rectificamos (valor absoluto) y la
//   pasamos por un filtro de media movil de 200 muestras. Eso nos da la envolvente
//   digital. Con la misma ventana sacamos tambien el valor RMS.
//   Fuera de la interrupcion, cada 20 ms, comparamos la senal con dos umbrales para
//   decidir si la mano se abre o se cierra.
//
// Elegimos 2 kHz porque el EMG de superficie llega mas o menos hasta 500 Hz y
// queriamos estar bien por encima del doble (Nyquist pide minimo 1 kHz).
// La media movil es de 200 muestras porque a 2 kHz son 100 ms, o sea 6 ciclos
// exactos de 60 Hz, y asi el ruido de la red se promedia y casi desaparece.

// ---------- Valores que se pueden cambiar para ajustar el comportamiento ----------
#define FS_HZ           2000    // frecuencia de muestreo en Hz
#define N_MEDIA         200     // cuantas muestras promedia la media movil (200 = 100 ms)
#define FUENTE_CONTROL  0       // con que senal se mueve la mano: 0 = A0 del circuito, 1 = media movil digital
#define INVERTIR_DEDOS  0       // 1 = los servos de D4 giran al reves que el pulgar
#define PULSO_ABIERTO   1000    // us -> mano abierta
#define PULSO_CERRADO   2000    // us -> mano cerrada
#define FRAC_CIERRA     0.35f   // cierra al 35% entre reposo y contraccion
#define FRAC_ABRE       0.15f   // abre al 15% (histeresis para que no tiemble)
#define MUESTRAS_CONF   5       // la senal tiene que pasar el umbral 5 veces seguidas (100 ms) para que cuente
#define ALFA            0.30f   // suavizado extra de la senal de control (0..1)
#define T_CALIB_MS      4000    // duracion de cada fase de la calibracion
#define PASO_SERVO_US    25      // arranque suave: el pulso cambia 25 us cada 20 ms (recorrido completo en ~0.8 s).
                                // Lo pusimos porque si el servo salta de golpe jala mucha corriente y nos tumbaba el USB
#define RANGO_MIN_V      0.010f  // diferencia minima reposo/contraccion aceptada en la calibracion (10 mV)
// -------------------------------------------------------------------------------------

#define ADC_A_VOLT      (3.3f / 4095.0f)        // convierte cuentas del ADC (12 bits) a voltios
#define N_COLA          512                     // tamano de la cola de muestras hacia la PC (potencia de 2)

// Una muestra lista para enviar a la PC
typedef struct { uint16_t cruda; uint16_t mav16; uint16_t a0; uint8_t mano; } muestra_t;

// ---- variables que actualiza la interrupcion de muestreo (volatile) ----
static int16_t           ventana[N_MEDIA];      // ultimas N muestras (sin continua) para la media movil
static uint16_t          i_vent      = 0;       // posicion actual dentro de la ventana
static uint32_t          suma_abs    = 0;       // suma de |x| de la ventana  -> media movil
static uint32_t          suma_cuad   = 0;       // suma de x^2 de la ventana -> RMS
static uint16_t          vent_a0[N_MEDIA];      // ultimas N muestras de A0
static uint32_t          suma_a0     = 0;       // suma de A0 -> promedio de 100 ms (quita el rizado de 60 Hz)
static int32_t           dc_q16      = 2048 << 16; // nivel de continua estimado (formato Q16), arranca en media escala
static volatile muestra_t cola[N_COLA];         // cola circular: la interrupcion escribe, el lazo principal envia
static volatile uint16_t cola_w      = 0, cola_r = 0;
static volatile uint8_t  flag_ctrl   = 0;       // se activa cada 20 ms (50 Hz): toca ejecutar el control del servo
static volatile uint8_t  flag_texto  = 0;       // se activa cada 10 ms (100 Hz): toca enviar una linea de texto
static volatile uint16_t ult_cruda   = 2048, ult_a0 = 0;

// ---- variables visibles en Live Expressions / SWV ----
volatile float    a1_v        = 1.65f;  // ultima muestra cruda de A1 (V)
volatile float    mav_v       = 0.0f;   // salida del filtro de media movil (V)
volatile float    rms_v       = 0.0f;   // valor RMS de la ventana (V)  -> parametro fisiologico
volatile float    a0_v        = 0.0f;   // envolvente analogica A0 (V)
volatile float    emg_v       = 0.0f;   // senal de control ya suavizada (V)
volatile uint32_t emg_mv      = 0;      // la misma en mV (grafica SWV)
volatile uint32_t cierra_mv   = 0;      // umbral para cerrar en mV (grafica SWV)
volatile uint32_t abre_mv     = 0;      // umbral para abrir en mV (grafica SWV)
volatile uint32_t mano_mv     = 0;      // estado de la mano para la grafica: 0 = abierta, valor alto = cerrada
volatile uint8_t  cerrado     = 0;      // 1 = mano cerrada
volatile float    umbral_on   = 1.00f;  // umbral para cerrar (se calcula en la calibracion)
volatile float    umbral_off  = 0.60f;  // umbral para abrir
volatile float    v_reposo    = 0.0f;   // nivel medido con el brazo relajado
volatile float    v_contraido = 0.0f;   // nivel medido apretando
volatile uint8_t  pedir_calib = 0;      // se pone a 1 al pulsar el boton azul B1
volatile uint8_t  modo_binario = 0;     // 0 = texto (Serial Plotter), 1 = binario a 2 kHz (app de MATLAB)

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
UART_HandleTypeDef hlpuart1;

// =============================== PUERTO SERIE ========================================
// LPUART1 sale por el USB del ST-LINK (PA2 = TX, PA3 = RX) a 921600 baudios.
// Se necesita esa velocidad para enviar las 2000 muestras por segundo en modo binario.
void serie_init(void)
{
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_LPUART1_CLK_ENABLE();
  g.Pin = GPIO_PIN_2 | GPIO_PIN_3;
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  g.Alternate = GPIO_AF12_LPUART1;
  HAL_GPIO_Init(GPIOA, &g);

  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 921600;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  HAL_UART_Init(&hlpuart1);
}

// Escribe un numero con 3 decimales en el texto 'b' (asi no se usa printf con float)
static int pon_float(char *b, float v)
{
  int n = 0;
  if (v < 0) { b[n++] = '-'; v = -v; }
  uint32_t m = (uint32_t)(v * 1000.0f + 0.5f);
  uint32_t e = m / 1000, d = m % 1000;
  char t[12]; int k = 0;
  do { t[k++] = (char)('0' + e % 10); e /= 10; } while (e);
  while (k) b[n++] = t[--k];
  b[n++] = '.';
  b[n++] = (char)('0' + d / 100); b[n++] = (char)('0' + (d / 10) % 10); b[n++] = (char)('0' + d % 10);
  return n;
}

static int pon_txt(char *b, const char *t) { int n = 0; while (t[n]) { b[n] = t[n]; n++; } return n; }

// Linea de texto para el Serial Plotter:  A1_cruda, media movil (x5 para verla), RMS (x5), A0 y estado de la mano
static void enviar_texto(void)
{
  char b[128]; int n = 0;
  n += pon_txt(b + n, "A1_cruda:");    n += pon_float(b + n, a1_v);
  n += pon_txt(b + n, ",A1_MAV_x5:");  n += pon_float(b + n, mav_v * 5.0f);
  n += pon_txt(b + n, ",A1_RMS_x5:");  n += pon_float(b + n, rms_v * 5.0f);
  n += pon_txt(b + n, ",A0_env:");     n += pon_float(b + n, a0_v);
  n += pon_txt(b + n, ",Mano:");       n += pon_float(b + n, cerrado ? 3.0f : 0.0f);
  b[n++] = '\r'; b[n++] = '\n';
  HAL_UART_Transmit(&hlpuart1, (uint8_t *)b, (uint16_t)n, 20);
}

// Atiende el puerto serie. Se llama todo el tiempo desde el lazo principal.
//  - Si la PC manda 'B' pasa a modo binario (app de MATLAB); con 'T' vuelve a texto (Serial Plotter).
//  - Modo binario: envia TODAS las muestras (2 kHz). Trama de 9 bytes:
//       0xA5 0x5A | cruda (2 bytes) | MAV x16 (2 bytes) | A0 (2 bytes) | mano (1 byte)   (en cuentas del ADC)
//  - Modo texto: envia una linea cada 10 ms.
static void atender_serie(void)
{
  // ---- recepcion de comandos ----
  if (__HAL_UART_GET_FLAG(&hlpuart1, UART_FLAG_ORE)) __HAL_UART_CLEAR_FLAG(&hlpuart1, UART_CLEAR_OREF);
  if (__HAL_UART_GET_FLAG(&hlpuart1, UART_FLAG_RXNE))
  {
    uint8_t c = (uint8_t)(hlpuart1.Instance->RDR & 0xFF);
    if (c == 'B' || c == 'b') modo_binario = 1;
    if (c == 'T' || c == 't') modo_binario = 0;
    if (c == 'C' || c == 'c') pedir_calib  = 1;      // 'C' = recalibrar desde la PC
  }

  // ---- envio de datos ----
  if (modo_binario)
  {
    uint8_t b[9 * 16]; int n = 0;
    while (cola_r != cola_w && n < (int)sizeof(b))    // vacia la cola (maximo 16 muestras por vuelta)
    {
      muestra_t m = cola[cola_r];
      cola_r = (uint16_t)((cola_r + 1) & (N_COLA - 1));
      b[n++] = 0xA5; b[n++] = 0x5A;
      b[n++] = (uint8_t)(m.cruda & 0xFF); b[n++] = (uint8_t)(m.cruda >> 8);
      b[n++] = (uint8_t)(m.mav16 & 0xFF); b[n++] = (uint8_t)(m.mav16 >> 8);
      b[n++] = (uint8_t)(m.a0    & 0xFF); b[n++] = (uint8_t)(m.a0    >> 8);
      b[n++] = m.mano;
    }
    if (n) HAL_UART_Transmit(&hlpuart1, b, (uint16_t)n, 20);
  }
  else
  {
    cola_r = cola_w;                                  // en modo texto la cola no se usa: se descarta
    if (flag_texto) { flag_texto = 0; enviar_texto(); }
  }
}

// ================================== ADC ==============================================
// Lee un canal del ADC1 escribiendo directamente en sus registros (rapido, para usar en la interrupcion).
// canal 1 = PA0 (A0), canal 2 = PA1 (A1). Devuelve 0..4095.
static inline uint16_t adc_leer(uint32_t canal)
{
  ADC1->SQR1 = (canal << ADC_SQR1_SQ1_Pos);     // secuencia de 1 sola conversion con ese canal
  ADC1->ISR  = ADC_ISR_EOC;                     // borra la bandera de fin de conversion
  ADC1->CR  |= ADC_CR_ADSTART;                  // arranca la conversion
  while (!(ADC1->ISR & ADC_ISR_EOC)) { }        // espera (~1.5 us)
  return (uint16_t)ADC1->DR;
}

// Prepara el ADC: PA1 como entrada analogica, tiempo de muestreo largo en los 2 canales y ADC encendido
static void adc_preparar(void)
{
  GPIO_InitTypeDef g = {0};
  ADC_ChannelConfTypeDef c = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  g.Pin = GPIO_PIN_1; g.Mode = GPIO_MODE_ANALOG; g.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &g);                     // PA1 (A1) analogico. PA0 ya lo configura CubeMX

  c.Rank = ADC_REGULAR_RANK_1;
  c.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;   // mas tiempo de muestreo = lectura mas estable
  c.SingleDiff = ADC_SINGLE_ENDED;
  c.OffsetNumber = ADC_OFFSET_NONE;
  c.Channel = ADC_CHANNEL_2; HAL_ADC_ConfigChannel(&hadc1, &c);   // A1 = PA1
  c.Channel = ADC_CHANNEL_1; HAL_ADC_ConfigChannel(&hadc1, &c);   // A0 = PA0

  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);          // autocalibracion del ADC
  HAL_ADC_Start(&hadc1);                                          // deja el ADC encendido
  HAL_ADC_PollForConversion(&hadc1, 10);
  (void)HAL_ADC_GetValue(&hadc1);
}

// ====================== MUESTREO A 2 kHz + FILTRO DE MEDIA MOVIL ======================
// Esta funcion se ejecuta 2000 veces por segundo (interrupcion del TIM2).
static void muestreo(void)
{
  static uint8_t div_ctrl = 0, div_txt = 0;

  uint16_t cruda = adc_leer(2);                 // A1: EMG cruda
  uint16_t a0    = adc_leer(1);                 // A0: envolvente analogica

  // 1) Quitar la continua (1.65 V): pasa altos de 1er orden muy lento (fc ~ 0.3 Hz)
  dc_q16 += (((int32_t)cruda << 16) - dc_q16) >> 10;
  int16_t x = (int16_t)((int32_t)cruda - (dc_q16 >> 16));

  // 2) y 3) Rectificado + media movil recursiva: se suma la muestra nueva y se resta la mas vieja.
  //         Costo: 2 sumas y 2 restas por muestra, sin importar N.
  int16_t  viejo = ventana[i_vent];
  ventana[i_vent] = x;
  suma_a0 += (uint32_t)a0 - (uint32_t)vent_a0[i_vent];   // media movil tambien para A0
  vent_a0[i_vent] = a0;
  i_vent = (uint16_t)((i_vent + 1) % N_MEDIA);
  suma_abs  += (uint32_t)(x < 0 ? -x : x) - (uint32_t)(viejo < 0 ? -viejo : viejo);
  // 4) suma de cuadrados para el RMS
  suma_cuad += (uint32_t)((int32_t)x * x) - (uint32_t)((int32_t)viejo * viejo);

  ult_cruda = cruda; ult_a0 = a0;

  // Guarda la muestra en la cola para la PC
  uint16_t w = cola_w;
  cola[w].cruda = cruda;
  cola[w].mav16 = (uint16_t)((suma_abs * 16u) / N_MEDIA);   // MAV con 4 bits extra de resolucion
  cola[w].a0    = a0;
  cola[w].mano  = cerrado;
  cola_w = (uint16_t)((w + 1) & (N_COLA - 1));

  // Avisos al lazo principal
  if (++div_ctrl >= FS_HZ / 50)  { div_ctrl = 0; flag_ctrl  = 1; }   // cada 20 ms
  if (++div_txt  >= FS_HZ / 100) { div_txt  = 0; flag_texto = 1; }   // cada 10 ms
}

// Interrupcion del temporizador TIM2 (2 kHz)
void TIM2_IRQHandler(void)
{
  if (TIM2->SR & TIM_SR_UIF)
  {
    TIM2->SR = ~TIM_SR_UIF;                     // borra la bandera
    muestreo();
  }
}

// Configura TIM2 para interrumpir a FS_HZ. Reloj del timer = 170 MHz.
static void muestreo_iniciar(void)
{
  __HAL_RCC_TIM2_CLK_ENABLE();
  TIM2->PSC  = 170 - 1;                         // 170 MHz / 170 = 1 MHz (1 cuenta = 1 us)
  TIM2->ARR  = (1000000 / FS_HZ) - 1;           // 500 us -> 2000 Hz
  TIM2->EGR  = TIM_EGR_UG;                      // carga PSC y ARR
  TIM2->SR   = 0;
  TIM2->DIER = TIM_DIER_UIE;                    // interrupcion por desbordamiento
  HAL_NVIC_SetPriority(TIM2_IRQn, 1, 0);        // prioridad menor que el SysTick (0) para no afectar HAL_Delay
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
  TIM2->CR1  = TIM_CR1_CEN;                     // arranca
}

// Pasa los acumulados de la interrupcion a voltios y devuelve la senal que controla la mano
static float actualizar_medidas(void)
{
  uint32_t sa, sc, s0; uint16_t cr;
  __disable_irq();                              // copia coherente de las variables de la interrupcion
  sa = suma_abs; sc = suma_cuad; s0 = suma_a0; cr = ult_cruda;
  __enable_irq();

  a1_v  = (float)cr * ADC_A_VOLT;
  a0_v  = ((float)s0 / (float)N_MEDIA) * ADC_A_VOLT;                 // A0 promediado en 100 ms
  mav_v = ((float)sa / (float)N_MEDIA) * ADC_A_VOLT;                 // media movil del valor absoluto
  float ms = (float)sc / (float)N_MEDIA;                             // media de los cuadrados
  float r = ms > 0.0f ? ms : 0.0f;                                   // raiz cuadrada por Newton (sin libreria math)
  if (r > 0.0f) { float y = r; for (int i = 0; i < 12; i++) y = 0.5f * (y + r / y); r = y; }
  rms_v = r * ADC_A_VOLT;

  return FUENTE_CONTROL ? mav_v : a0_v;
}

// ================================= SERVOS ============================================
// D5 (PB4, TIM3_CH1) = pulgar.  D4 (PB5, TIM3_CH2) = los otros 4 dedos.
static void servos_iniciar(void)
{
  GPIO_InitTypeDef g = {0};
  TIM_OC_InitTypeDef oc = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();
  g.Pin = GPIO_PIN_5; g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW; g.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOB, &g);                     // PB5 como salida PWM (PB4 ya lo configura CubeMX)

  oc.OCMode = TIM_OCMODE_PWM1; oc.Pulse = PULSO_ABIERTO;
  oc.OCPolarity = TIM_OCPOLARITY_HIGH; oc.OCFastMode = TIM_OCFAST_DISABLE;
  HAL_TIM_PWM_ConfigChannel(&htim3, &oc, TIM_CHANNEL_2);

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);     // PWM de 50 Hz en D5
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);     // PWM de 50 Hz en D4
}

// Mueve la mano: 1 = cerrar, 0 = abrir.  Se llama cada 20 ms.
// El pulso avanza poco a poco (PASO_SERVO_US por llamada) hasta el destino: arranque suave.
static void mano_mover(uint8_t cerrar)
{
  static uint32_t pulso = PULSO_ABIERTO;                      // posicion actual
  uint32_t destino = cerrar ? PULSO_CERRADO : PULSO_ABIERTO;

  if (pulso < destino) { pulso += PASO_SERVO_US; if (pulso > destino) pulso = destino; }
  if (pulso > destino) { pulso -= PASO_SERVO_US; if (pulso < destino) pulso = destino; }

#if INVERTIR_DEDOS
  uint32_t dedos = PULSO_ABIERTO + PULSO_CERRADO - pulso;     // giro en sentido contrario
#else
  uint32_t dedos = pulso;
#endif
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pulso);        // pulgar (D5)
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, dedos);        // otros dedos (D4)
}

// ================================ CALIBRACION ========================================
// Mide la senal de control durante 'ms' milisegundos.
// Devuelve el promedio (maximo = 0) o el valor maximo (maximo = 1). El LED parpadea mientras mide.
static float medir_fase(uint32_t ms, uint8_t maximo, uint32_t parpadeo_ms)
{
  float acc = 0.0f, mx = 0.0f;
  uint32_t n = 0;
  uint32_t t0 = HAL_GetTick(), tled = t0;
  while (HAL_GetTick() - t0 < ms)
  {
    atender_serie();                            // sigue enviando datos a la PC
    if (flag_ctrl)
    {
      flag_ctrl = 0;
      float v = actualizar_medidas();
      acc += v; n++;
      if (v > mx) mx = v;
      emg_v = v; emg_mv = (uint32_t)(v * 1000.0f);
    }
    if (HAL_GetTick() - tled >= parpadeo_ms) { BSP_LED_Toggle(LED_GREEN); tled = HAL_GetTick(); }
  }
  BSP_LED_Off(LED_GREEN);
  return maximo ? mx : (n ? acc / (float)n : 0.0f);
}

// Calibracion:  1) RELAJA el brazo (LED lento, 4 s)   2) APRIETA con fuerza normal (LED rapido, 4 s)
// Con esos dos niveles se calculan los umbrales para cerrar y abrir la mano.
void calibrar(void)
{
  cerrado = 0;
  for (int i = 0; i < 50; i++) { mano_mover(0); HAL_Delay(20); }   // abre la mano suavemente (1 s)

  v_reposo    = medir_fase(T_CALIB_MS, 0, 500);   // relajado: promedio
  HAL_Delay(500);
  v_contraido = medir_fase(T_CALIB_MS, 1, 100);   // apretando: maximo

  float rango = v_contraido - v_reposo;
  if (rango < RANGO_MIN_V) rango = RANGO_MIN_V;   // evita umbrales pegados si la senal fue muy debil
  umbral_on  = v_reposo + FRAC_CIERRA * rango;
  umbral_off = v_reposo + FRAC_ABRE   * rango;

  // 3 destellos = calibracion terminada
  for (int i = 0; i < 3; i++) { BSP_LED_On(LED_GREEN); HAL_Delay(150); BSP_LED_Off(LED_GREEN); HAL_Delay(150); }
  emg_v = v_reposo;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  BSP_LED_Init(LED_GREEN);
  serie_init();            // puerto serie a 921600 baudios
  adc_preparar();          // ADC: canales A0 y A1
  servos_iniciar();        // PWM de 50 Hz en D5 y D4
  mano_mover(0);           // arranca con la mano abierta
  muestreo_iniciar();      // interrupcion de muestreo a 2 kHz (aqui corre la media movil)
  calibrar();              // calibra con tu brazo al arrancar

/* USER CODE END 2 */

  /* Initialize led */
  BSP_LED_Init(LED_GREEN);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    atender_serie();                              // envia datos a la PC y recibe comandos

    if (pedir_calib) { pedir_calib = 0; calibrar(); }   // boton azul B1 o comando 'C'

    if (flag_ctrl)                                // control de la mano: 50 veces por segundo
    {
      flag_ctrl = 0;

      float v = actualizar_medidas();             // A0 o media movil, segun FUENTE_CONTROL
      emg_v  = (1.0f - ALFA) * emg_v + ALFA * v;  // suavizado extra
      emg_mv = (uint32_t)(emg_v * 1000.0f);

      // Histeresis + confirmacion: la senal debe pasar el umbral 100 ms seguidos
      static uint8_t cuenta = 0;
      if (!cerrado)
      {
        cuenta = (emg_v > umbral_on) ? (uint8_t)(cuenta + 1) : 0;
        if (cuenta >= MUESTRAS_CONF) { cerrado = 1; cuenta = 0; }
      }
      else
      {
        cuenta = (emg_v < umbral_off) ? (uint8_t)(cuenta + 1) : 0;
        if (cuenta >= MUESTRAS_CONF) { cerrado = 0; cuenta = 0; }
      }

      mano_mover(cerrado);                        // mueve los servos

      // Copias en mV para verlas en la grafica SWV junto a la senal
      cierra_mv = (uint32_t)(umbral_on  * 1000.0f);
      abre_mv   = (uint32_t)(umbral_off * 1000.0f);
      mano_mv   = cerrado ? (uint32_t)(umbral_on * 1300.0f) : 0;
      if (cerrado) BSP_LED_On(LED_GREEN); else BSP_LED_Off(LED_GREEN);   // LED verde = mano cerrada
    }

  }   // fin del while(1)
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 169;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pins : LPUART1_TX_Pin LPUART1_RX_Pin */
  GPIO_InitStruct.Pin = LPUART1_TX_Pin|LPUART1_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF12_LPUART1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

// Boton azul B1 (USER): pide una nueva calibracion
void BSP_PB_Callback(Button_TypeDef Button)
{
  if (Button == BUTTON_USER) pedir_calib = 1;
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
