/*
 * SEGUIDOR DE LÍNEA DUAL-CORE | Raspberry Pi Pico (RP2040)
 * Une motores.c (2 motores DC + encoders por IRQ + control paralelo M.I.M.+PID+Adaline) con la regleta de 16 sensores.
 *
 *   NÚCLEO 0 (sensores + comunicación)            NÚCLEO 1 (control, tiempo real)
 *   ─────────────────────────────────            ─────────────────────────────────
 *   · USB: única dueña de printf/getchar          · lazo interno de velocidad de cada motor (Ts, 25 ms)
 *   · regleta: ADC + mux + emisores IR            · lazo externo de posición (PID) -> giro
 *   · posición por centroide local       · máquina de estados de línea perdida
 *   · comandos 'v..' de la regleta                · comandos de motores y del seguidor
 *            │  seqlock (posición, L[16], t)  ───────────►  │
 *            │  cola RX (bytes del USB)       ───────────►  │
 *            ◄──────────  cola TX (texto de telemetría) ────┘
 *
 * El núcleo 1 no toca el USB: escribe su texto en una cola (cprintf) y el núcleo 0 la vacía. Si el USB se
 * atasca, la cola descarta líneas pero el control NO se bloquea. El núcleo 1 espera cada periodo con
 * busy_wait_until (no con alarmas), así su temporización no depende de las interrupciones del núcleo 0.
 *
 * COMANDOS (USB, texto):
 *   Motores (como en motores.c):  l lectura | p perfil | m manual | x detener | 1S.. 1K.. 1I.. 1D.. 1F.. etc.
 *   s   SEGUIR LÍNEA (cascada: posición -> giro -> consigna de cada rueda -> lazo de velocidad)
 *   Parámetros del seguidor (línea terminada en Enter, valen en reposo y dentro de 's'):
 *     GV<rpm> velocidad de crucero | GN<rpm> velocidad mínima | GC<k> frenado en curva (0 = velocidad fija)
 *     GK<kp> GI<ki> GD<kd> PID de posición (entrada e = pos/39 en [-1,1], salida giro en RPM)
 *     GA<rpm/s> rampa de aceleración | GM<rpm> límite por rueda | GS<+1|-1> sentido del giro
 *     GP<rpm> pivote en búsqueda | GT<ms> tiempo de inercia | GB<ms> tiempo de búsqueda | GE<banda> banda muerta
 *     GU<mu> tasa de aprendizaje de la neurona adaptativa (0 = apagada, 0.01 por defecto) | GR reinicia sus pesos
     G?  imprime los parámetros
 *   Bluetooth (UART0, 9600 baudios): acepta los mismos comandos que el USB y devuelve los avisos '#'
 *     y, en marcha, M,t_ms,pos_mm,rpmIzq,rpmDer,giro,vbase,fase  (5 veces por segundo)
 *   Regleta (línea 'v<n>' + Enter; atendidos por el núcleo 0):
 *     v0 menú | v1 ADC_OFF | v2 ADC_ON | v3 X=OFF-ON | v4 captura BLANCO | v5 captura NEGRO
 *     v6 Y normalizado | v7 L=1023-Y | v8 posición en vivo (hasta v9 o 'x')   (v1-v7 duran 30 s)
 *   Antes de 's' hay que calibrar: v4 (sensores sobre blanco) y v5 (sobre negro).
 *
 * Telemetría de motores: igual que motores.c + al final  lpos,lest,elin,giro,vbase,fase
 *   lpos = posición de la línea [mm, -39..+39, + = derecha] | lest = 0 sin calibrar, 1 línea, 2 perdida
 *   elin = error normalizado | giro = salida del PID de posición [RPM] | vbase = velocidad lineal [RPM]
 *   fase = 0 siguiendo, 1 inercia (brecha), 2 búsqueda, 3 parada de seguridad
 */

#include <math.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"
#include "hardware/uart.h"
#include "hardware/flash.h"
#include "pico/flash.h"


// ======================= REGLETA: CONSTANTES (compartidas) ==================
#define NUM_SENSORES                 16
#define POS_MIN                     (-45.0f)   // sensor 0  [mm]
#define POS_MAX                     (45.0f)    // sensor 15 [mm]  (paso de 6 mm)
#define SENS_PERIODO_US              2000u     // la regleta publica cada 2 ms (antes 10 ms)
#define SENS_VIEJO_US                100000u   // dato de regleta más viejo que esto = regleta caída
#define SENS_SIN_CAL                 0
#define SENS_OK                      1
#define SENS_PERDIDA                 2

// ====================== COMUNICACIÓN ENTRE NÚCLEOS =========================
// Modo del núcleo 1 (lo escribe el núcleo 1, lo lee el núcleo 0)
#define MODO_REPOSO 0
#define MODO_LECTURA 1
#define MODO_PERFIL 2
#define MODO_MANUAL 3
#define MODO_SEGUIR 4
static volatile uint8_t g_modo = MODO_REPOSO;
// BOT1: buzones independientes de la cola USB/BT (escritor unico por bandera).
static volatile uint32_t bot_inicio_seq, bot_inicio_ack;
static volatile uint32_t bot_stop_seq, bot_stop_ack;


// --- cola de salida: núcleo 1 (productor) -> núcleo 0 (consumidor). Índices libres de 32 bits.
#define TX_SZ 16384u
static char tx_buf[TX_SZ];
static volatile uint32_t tx_head, tx_tail, tx_perdidos;

// printf del núcleo 1: formatea y deja la línea completa en la cola (o la descarta si no cabe)
static int cprintf(const char *fmt, ...) {
    char tmp[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(tmp, sizeof tmp, fmt, ap);
    va_end(ap);
    if (n <= 0) return n;
    if (n >= (int)sizeof tmp) n = (int)sizeof tmp - 1;
    const uint32_t h = tx_head, t = tx_tail;
    if ((TX_SZ - 1u) - (h - t) < (uint32_t)n) { tx_perdidos++; return 0; }
    for (int i = 0; i < n; i++) tx_buf[(h + (uint32_t)i) & (TX_SZ - 1u)] = tmp[i];
    __dmb();
    tx_head = h + (uint32_t)n;
    return n;
}

// Bluetooth (módulo DX-BT04-E en UART0; de fábrica 9600 baudios 8N1)
#define PIN_BT_RESET 24         // reset del módulo por Q2: en bajo = módulo funcionando
#define BT_UART      uart0
#define BT_TX_PIN    0
#define BT_RX_PIN    1
#define BT_BAUD      9600
// ---------------------------- BLUETOOTH (solo núcleo 0) ----------------------------
// Entrada: cada byte recibido por BT se trata igual que uno del USB (rx_caracter): sirven todos los comandos.
// Salida:  (1) las líneas de texto que empiezan por '#' (avisos y parámetros) se copian al BT;
//          (2) en marcha, un registro corto de monitoreo 5 veces por segundo:
//              M,t_ms,pos_mm,rpmIzq,rpmDer,giro,vbase,fase     (a 9600 baudios no cabe la telemetría completa)
#define BT_TXQ 2048u
static char bt_q[BT_TXQ];
static uint32_t bt_h = 0, bt_t = 0;
static char bt_linea[200];
static uint16_t bt_n = 0;
static bool bt_ok = false;

static void bt_linea_enviar(const char *b, uint32_t n) {          // línea completa o nada
    if (!bt_ok || (BT_TXQ - 1u) - (bt_h - bt_t) < n) return;
    for (uint32_t i = 0; i < n; i++) bt_q[(bt_h + i) & (BT_TXQ - 1u)] = b[i];
    bt_h += n;
}
static void bt_texto(const char *s) { bt_linea_enviar(s, (uint32_t)strlen(s)); }
static void bt_filtro(char c) {                                   // copia al BT solo las líneas '#'
    if (bt_n < sizeof bt_linea) bt_linea[bt_n++] = c;
    if (c == '\n') {
        if (bt_n < sizeof bt_linea && bt_linea[0] == '#') bt_linea_enviar(bt_linea, bt_n);
        bt_n = 0;
    }
}
static void bt_pump(void) {
    while (bt_t != bt_h && uart_is_writable(BT_UART)) {
        uart_putc_raw(BT_UART, bt_q[bt_t & (BT_TXQ - 1u)]);
        bt_t++;
    }
}
static void bt_iniciar(void) {
    gpio_init(PIN_BT_RESET); gpio_set_dir(PIN_BT_RESET, GPIO_OUT); gpio_put(PIN_BT_RESET, 0);
    uart_init(BT_UART, BT_BAUD);
    gpio_set_function(BT_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(BT_RX_PIN, GPIO_FUNC_UART);
    uart_set_fifo_enabled(BT_UART, true);
    bt_ok = true;
}

// Monitoreo del seguidor: el núcleo 1 deja el último valor; el núcleo 0 lo formatea y lo envía.
typedef struct { volatile uint32_t seq; float pos, vl, vr, giro, vbase; uint8_t fase; } bt_mon_t;
static bt_mon_t g_btm;
static void bt_mon_publicar(float pos, float vl, float vr, float giro, float vbase, uint8_t fase) {   // núcleo 1
    g_btm.seq++; __dmb();
    g_btm.pos = pos; g_btm.vl = vl; g_btm.vr = vr; g_btm.giro = giro; g_btm.vbase = vbase; g_btm.fase = fase;
    __dmb(); g_btm.seq++;
}
static void bt_monitor_tarea(void);   // definida más abajo (usa g_modo)

// Núcleo 0: envía por USB lo que haya en la cola
static void tx_vaciar(void) {
    uint32_t t = tx_tail;
    const uint32_t h = tx_head;
    if (h == t) return;
    __dmb();
    while (t != h) {
        const uint32_t i = t & (TX_SZ - 1u);
        uint32_t n = h - t;
        if (n > TX_SZ - i) n = TX_SZ - i;
        if (stdio_usb_connected()) fwrite(&tx_buf[i], 1, n, stdout);
        for (uint32_t k = 0; k < n; k++) bt_filtro(tx_buf[i + k]);
        t += n;
    }
    if (stdio_usb_connected()) fflush(stdout);
    __dmb();
    tx_tail = t;
}

// --- cola de entrada: núcleo 0 (bytes del USB) -> núcleo 1
#define RX_SZ 512u
static char rx_buf[RX_SZ];
static volatile uint32_t rx_head, rx_tail;

static void rx_push(char c) {                       // núcleo 0
    const uint32_t h = rx_head;
    if (h - rx_tail >= RX_SZ) return;
    rx_buf[h & (RX_SZ - 1u)] = c;
    __dmb();
    rx_head = h + 1u;
}
static int rx_pop(void) {                           // núcleo 1 (reemplaza a getchar_timeout_us(0))
    const uint32_t t = rx_tail;
    if (t == rx_head) return PICO_ERROR_TIMEOUT;
    __dmb();
    const int c = (unsigned char)rx_buf[t & (RX_SZ - 1u)];
    __dmb();
    rx_tail = t + 1u;
    return c;
}

// --- posición de la línea: núcleo 0 (escribe) -> núcleo 1 (lee). Seqlock: sin bloqueos ni mutex.
typedef struct {
    float    pos;                       // [mm]
    uint32_t t_us;                      // time_us_32() de la lectura
    uint32_t n;                         // contador de lecturas
    uint32_t adquisicion_us;            // duracion de adquisicion y estimacion
    uint8_t  estado;                    // SENS_*
    uint16_t L[NUM_SENSORES];           // intensidad de línea 0..1023
} sens_dato_t;
static sens_dato_t g_sd;
static volatile uint32_t g_sd_seq;

static void sens_publicar(const sens_dato_t *d) {   // núcleo 0
    const uint32_t s = g_sd_seq;
    g_sd_seq = s + 1u;                  // impar = escribiendo
    __dmb();
    memcpy(&g_sd, d, sizeof g_sd);
    __dmb();
    g_sd_seq = s + 2u;
}
static bool sens_leer(sens_dato_t *out) {           // núcleo 1; false si no obtuvo copia coherente
    for (int i = 0; i < 8; i++) {
        const uint32_t s1 = g_sd_seq;
        if (s1 & 1u) continue;
        __dmb();
        memcpy(out, &g_sd, sizeof *out);
        __dmb();
        if (g_sd_seq == s1) return true;
    }
    return false;
}

// ============================ CONFIGURACIÓN DE MOTORES ======================
// ============================ CONFIGURACIÓN ============================
#define N_MOT       2

// ===================== MAPA DE PINES DE LA PLACA PROPIA (PLACA_2026) =====================
// Drivers de motor (probados en la placa con la tabla de verdad, comando 'd'): se comportan como un puente con
// dos entradas A y B (los pines que el esquemático llama PH y EN), con nSLEEP en alto = activo:
//   A=1,B=0 -> gira en sentido POSITIVO | A=0,B=1 -> sentido NEGATIVO | A=B=1 -> FRENO | A=B=0 -> parado
// Para mover: la entrada "activa" se deja en 1 y la otra recibe un PWM INVERTIDO (activo en bajo); en el
// tiempo apagado del PWM ambas quedan en 1 = freno (decaimiento lento, respuesta lineal en los dos sentidos).
// Motor 1 = U6/J4, Motor 2 = U1/J3.
#define M1_PWM_PIN   10         // entrada B del puente del motor 1 (EN en el esquemático)
#define M1_PH_PIN     2         // entrada A (PH en el esquemático)
#define M1_SLP_PIN    3         // nSLEEP
#define M2_PWM_PIN    6         // entrada B del motor 2
#define M2_PH_PIN    27         // entrada A del motor 2
#define M2_SLP_PIN   19
// Encoders (por interrupción de GPIO: M1 usa GP7/GP16, que no son consecutivos y no sirven para el PIO)
#define ENC1_A_PIN    7
#define ENC1_B_PIN   16
#define ENC2_A_PIN   22
#define ENC2_B_PIN   23
// Polaridad del puente: poner 1 en el motor cuyo "adelante" salga al revés
#define RUEDA_DIAM_MM 23.0f     // rueda (rin + silicona); 1 RPM de rueda = 1.204 mm/s
#define M1_INVERTIR   0
#define M2_INVERTIR   1         // motor 2 montado al revés: invierte el sentido del puente
// Placa: retención de alimentación, botones y LEDs
#define PIN_LATCH    29         // ENC: base de Q1, que en paralelo con el interruptor SW1 pone en marcha la alimentación.
                                // En alto la placa NO se apaga con SW1 (queda retenida). Se deja en bajo para que SW1 apague.
#define LATCH_ACTIVO 0          // 1 = retener la alimentación por software (solo si SW1 fuera un pulsador)
#define PIN_BOT1     20         // inicio / paro (activo en bajo, pull-up externo)
#define PIN_BOT2     21         // calibración (blanco, luego negro)
#define PIN_LED1     18
#define PIN_LED2     17
#define PIN_LED3     25

// +1 = cuenta positiva cuando A adelanta a B.
// Poner -1 si "adelante" da RPM negativas.
#define ENCODER_SIGNO_1 (+1)
#define ENCODER_SIGNO_2 (-1)     // al invertir el motor 2, su encoder cuenta al revés: se compensa aquí
static const int8_t ENC_SIGNO[2] = {ENCODER_SIGNO_1, ENCODER_SIGNO_2};

static const uint8_t  PWM_PIN[N_MOT]  = {M1_PWM_PIN, M2_PWM_PIN};
static const uint8_t  PH_PIN[N_MOT]   = {M1_PH_PIN, M2_PH_PIN};
static const uint8_t  SLP_PIN[N_MOT]  = {M1_SLP_PIN, M2_SLP_PIN};
static const bool     INVERTIR[N_MOT] = {M1_INVERTIR, M2_INVERTIR};
static const uint8_t  ENC_A[N_MOT]    = {ENC1_A_PIN, ENC2_A_PIN};
static const uint8_t  ENC_B[N_MOT]    = {ENC1_B_PIN, ENC2_B_PIN};

typedef struct {
    float k;        // ganancia estática del modelo directo [RPM / cuenta de PWM]
    float tau;      // constante de tiempo [s]
    float tm;       // tiempo muerto aparente [s]
    float inv_b0;   // modelo inverso: u1 = inv_b0 * RPM_D  [PWM / RPM]
    float kp;       // PID inicial [PWM / RPM]
    float ti;       // [s]
    float td;       // [s]
} motor_par_t;
static const motor_par_t MOTOR_PAR[N_MOT] = {
    {0.690f, 0.0366f, 0.0143f, 1.398f, 2.113f, 0.08f, 0.00715f},    // motor 1
    {0.651f, 0.0409f, 0.0125f, 1.480f, 2.113f, 0.08f, 0.00715f},    // motor 2
};

// Encoder: pulsos por canal y por vuelta del eje de SALIDA. Se cuenta en x4 -> 140 cuentas/vuelta (medido con el motor de la guía; verificar con los motores del robot).
#define PULSOS_BASE_X1      35.0f
#define DECOD_PIO           4           // decodificación x4
#define ENC_SUBPASOS        64          // subpasos por cuenta x4 (ejemplo de pico-examples)

// Muestreo (ajustable en ejecución con T)
#define TS_US_INICIAL   10000u      // V6.2: 10 ms
#define TS_MIN_MS       2.0f
#define TS_MAX_MS       200.0f

#define PWM_MAX         4095u       // 12 bits
#define FILTRO_N        3           // valor por defecto
#define FILTRO_MAX      32

// Ganancias iniciales (se normalizan para sumar 1)
#define G1_INICIAL      0.5f        // M.I.M.
#define G2_INICIAL      0.3f        // PID
#define G3_INICIAL      0.2f        // Adaline

// PID: Kp, Ti y Td iniciales de cada motor estan en MOTOR_PAR (se cambian en caliente con K, I, D)
#define PID_N           10.0f       // filtro de la derivada: Tf = Td / N

// Neurona Adaline
#define ADA_EPS         0.01f
#define N_PESOS         5           // W0 (sesgo), W1 e[k], W2 e[k-1], W3 e[k-2], W4 u_T[k-1]
#define RPM_ESC         2800.0f
#define INV_RPM_ESC     (1.0f / RPM_ESC)
#define INV_PWM_MAX     (1.0f / (float)PWM_MAX)
#define ALFA_INICIAL    0.1f
#define ALFA_MAX        1.0f
#define W_LIM           10.0f
#define W_INIT_AMP      0.01f
#define APRENDE_INICIAL true

#define REF_LIM         2800.0f     // límite del setpoint (RPM)

// Perfil de referencia (comando 'p'); ambos motores siguen el mismo perfil a la vez
static const float REF_RPM[] = {0.0f, 500.0f, 1000.0f, 1500.0f, 1000.0f, 500.0f, 0.0f};
#define N_REF           (sizeof(REF_RPM) / sizeof(REF_RPM[0]))
#define T_ESCALON_US    2000000u
#define PERFIL_REPS     3

#define CMD_LECTURA  'l'
#define CMD_CONTROL  'p'
#define CMD_MANUAL   'm'
#define CMD_SEGUIR   's'
#define CMD_STOP     'x'
#define CMD_DIAG     'd'

#define EV_STOP  0x01u
#define EV_CFG   0x02u

// ====================== CONFIGURACIÓN EN EJECUCIÓN ======================
static uint32_t g_ts_us = TS_US_INICIAL;
static float    g_ts_s, g_inv_ts;           // Ts [s] y 1/Ts
static float    g_ppr_base = PULSOS_BASE_X1;
static float    g_cuentas_rev;              // cuentas x4 por vuelta = ppr_base * 4
static float    g_rpm_por_cuenta;           // RPM que representa una cuenta en un periodo Ts
static float    g_rpm_por_subpaso;          // RPM por (subpaso / s)
static float    g_grados_por_cuenta;        // posición angular por cuenta

// ====================== ENCODERS: DECODIFICACIÓN x4 POR INTERRUPCIÓN ======================
// Cada transición de A o B (x4) llega por IRQ de GPIO al núcleo 1 (se registra desde core1_main).
// Se guarda el contador y las marcas de tiempo de las últimas 4 transiciones; la velocidad se obtiene
// como 4 cuentas / tiempo transcurrido (un ciclo eléctrico completo), lo que anula el error de fase
// entre flancos y da resolución de ~1 us sin depender del periodo de control.
// A 1.5 m/s (~1660 rpm de rueda, 140 cuentas/vuelta) son unas 3.9k IRQ/s por motor: carga despreciable.
typedef struct {
    volatile int32_t  cnt;          // cuentas x4 acumuladas
    volatile uint32_t t[5];         // 5 marcas de tiempo [us] = 4 intervalos (un ciclo completo) (t[0] = última)
    volatile int8_t   dir;          // sentido de la última transición (+1/-1)
    uint8_t           prev;         // estado previo (A<<1)|B
    volatile uint32_t nmal;         // saltos inválidos (se saltó un estado: ruido o pérdida de flancos)
    volatile uint32_t nfilt;        // transiciones descartadas por llegar demasiado pronto (rebote/ruido)
} enc_sw_t;
#define ENC_MIN_US 30u              // separación mínima entre transiciones válidas (el máximo real es ~250 us)
static enc_sw_t g_enc[N_MOT];

typedef struct {
    uint32_t raw_step;              // cuentas x4 (para tick_esperar)
    int      speed;                 // [subpasos/s] (ENC_SUBPASOS subpasos por cuenta)
    int      stopped;
} substep_state_t;
static substep_state_t g_ss[N_MOT];
static uint32_t paso_prev[N_MOT];       // raw_step de la muestra anterior
static float    g_rpm_ss[N_MOT];        // RPM de la última muestra (con signo corregido)

// Tabla de cuadratura: índice (prev<<2)|nuevo; +1 / -1 / 0 (salto inválido)
static const int8_t ENC_TABLA[16] = {0, -1, +1, 0,  +1, 0, 0, -1,  -1, 0, 0, +1,  0, +1, -1, 0};

static void __not_in_flash_func(enc_irq)(uint gpio, uint32_t events) {
    (void)gpio; (void)events;
    const uint32_t all = gpio_get_all();
    const uint32_t ahora = time_us_32();
    for (uint8_t m = 0; m < N_MOT; m++) {
        enc_sw_t *e = &g_enc[m];
        const uint8_t nuevo = (uint8_t)((((all >> ENC_A[m]) & 1u) << 1) | ((all >> ENC_B[m]) & 1u));
        if (nuevo == e->prev) continue;
        if ((uint32_t)(ahora - e->t[0]) < ENC_MIN_US) { e->nfilt++; continue; }   // ruido: no actualiza el estado
        const int8_t d = ENC_TABLA[(e->prev << 2) | nuevo];
        e->prev = nuevo;
        if (d == 0) { e->nmal++; continue; }
        e->cnt += d;
        e->dir = d;
        e->t[4] = e->t[3]; e->t[3] = e->t[2]; e->t[2] = e->t[1]; e->t[1] = e->t[0]; e->t[0] = ahora;
    }
}

// Se llama desde el núcleo 1 (la IRQ de GPIO queda atada al núcleo que la habilita)
static void encoders_iniciar(void) {
    const uint32_t ahora = time_us_32();
    for (uint8_t m = 0; m < N_MOT; m++) {
        gpio_init(ENC_A[m]); gpio_set_dir(ENC_A[m], GPIO_IN); gpio_pull_up(ENC_A[m]);
        gpio_init(ENC_B[m]); gpio_set_dir(ENC_B[m], GPIO_IN); gpio_pull_up(ENC_B[m]);
        g_enc[m].cnt = 0;
        g_enc[m].dir = 1;
        g_enc[m].nmal = 0; g_enc[m].nfilt = 0;
        for (int i = 0; i < 5; i++) g_enc[m].t[i] = ahora - 1000000u;
        g_enc[m].prev = (uint8_t)((gpio_get(ENC_A[m]) << 1) | gpio_get(ENC_B[m]));
        g_ss[m].raw_step = 0; g_ss[m].speed = 0; g_ss[m].stopped = 1;
    }
    gpio_set_irq_enabled_with_callback(ENC_A[0], GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true, &enc_irq);
    gpio_set_irq_enabled(ENC_B[0], GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
    gpio_set_irq_enabled(ENC_A[1], GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
    gpio_set_irq_enabled(ENC_B[1], GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
}

// Actualiza raw_step y speed [subpasos/s] a partir del contador y los tiempos (una vez por periodo)
static void substep_update(substep_state_t *st, uint8_t m) {
    enc_sw_t *e = &g_enc[m];
    uint32_t t0, t3;
    int8_t dir;
    int32_t cnt;
    do {                                            // lectura coherente frente a la IRQ
        cnt = e->cnt; t0 = e->t[0]; t3 = e->t[4]; dir = e->dir;
    } while (cnt != e->cnt || t0 != e->t[0]);
    const uint32_t ahora = time_us_32();
    const uint32_t desde = ahora - t0;              // tiempo sin transiciones
    const uint32_t span = t0 - t3;                  // duración de las últimas 4 cuentas
    float cps;                                      // cuentas por segundo (magnitud)
    if (desde > 100000u || span == 0u) {
        cps = 0.0f;
    } else {
        cps = 4.0e6f / (float)span;
        const float lim = 1.0e6f / (float)desde;    // si lleva más de 1 cuenta sin llegar, no puede ir más rápido
        if (desde > span / 4u && lim < cps) cps = lim;
    }
    st->raw_step = (uint32_t)cnt;
    st->speed = (int)((float)dir * cps * (float)ENC_SUBPASOS);
    st->stopped = (cps == 0.0f);
}

// Recalcula las constantes derivadas de Ts y pulsos por vuelta
static void config_recalcular(void) {
    g_ts_s = (float)g_ts_us * 1e-6f;
    g_inv_ts = 1.0f / g_ts_s;
    g_cuentas_rev = g_ppr_base * (float)DECOD_PIO;
    g_rpm_por_cuenta = 60.0f / (g_cuentas_rev * g_ts_s);
    g_rpm_por_subpaso = 60.0f / (g_cuentas_rev * (float)ENC_SUBPASOS);
    g_grados_por_cuenta = 360.0f / g_cuentas_rev;
}

static const char *const NOMBRE_FB[3] = {"media movil", "real-virtual", "tiempo entre flancos"};

static void imprimir_cfg(void) {
    cprintf("# CFG ts_ms=%.3f mult=%u base=%.1f cuentas_rev=%.1f rpm_por_cuenta=%.2f\n",
           (double)(g_ts_s * 1000.0f), (unsigned)DECOD_PIO, (double)g_ppr_base,
           (double)g_cuentas_rev, (double)g_rpm_por_cuenta);
}

// ================================ MOTORES ===============================
#define PWM_FULL  (PWM_MAX + 1u)        // nivel que mantiene la salida PWM siempre en alto
static inline void motor_set(uint8_t m, uint16_t pwm, bool adelante) {
    if (pwm > PWM_MAX) pwm = PWM_MAX;
    const uint16_t activo_bajo = (uint16_t)(PWM_FULL - pwm);       // pin en bajo durante "pwm" cuentas por periodo
    if (adelante != INVERTIR[m]) {                                 // sentido positivo: A=1 fijo, B = PWM invertido
        pwm_set_gpio_level(PH_PIN[m], PWM_FULL);
        pwm_set_gpio_level(PWM_PIN[m], activo_bajo);
    } else {                                                       // sentido negativo: B=1 fijo, A = PWM invertido
        pwm_set_gpio_level(PWM_PIN[m], PWM_FULL);
        pwm_set_gpio_level(PH_PIN[m], activo_bajo);
    }
}
static inline void motor_parar(uint8_t m) {
    pwm_set_gpio_level(PH_PIN[m], PWM_FULL);    // A=B=1: freno (nunca A=B=0, que dejaría el motor libre)
    pwm_set_gpio_level(PWM_PIN[m], PWM_FULL);
}
static inline void motores_parar(void) {
    for (uint8_t m = 0; m < N_MOT; m++) motor_parar(m);
}
// Freno activo: igual que parar (A=B=1 cortocircuita el motor)
static inline void motor_freno(uint8_t m) { motor_parar(m); }
static inline void motor_aplicar(uint8_t m, float u) {
    motor_set(m, (uint16_t)fabsf(u), u >= 0.0f);
}

// ======================= MUESTREO A PERIODO FIJO =======================
static absolute_time_t t_sig;
static uint32_t excedidos;

static inline void tick_iniciar(void) {
    t_sig = get_absolute_time();
    for (uint8_t m = 0; m < N_MOT; m++) {
        substep_update(&g_ss[m], m);
        paso_prev[m] = g_ss[m].raw_step;
        g_rpm_ss[m] = 0.0f;
    }
    excedidos = 0;
}

// Espera al siguiente tick; devuelve en d[] las cuentas x4 de cada encoder durante el periodo y deja en
// g_rpm_ss[] la velocidad medida por tiempo entre flancos.
static inline void tick_esperar(int32_t d[N_MOT]) {
    t_sig = delayed_by_us(t_sig, g_ts_us);
    if (absolute_time_diff_us(get_absolute_time(), t_sig) < 0) excedidos++;
    busy_wait_until(t_sig);    // espera activa: no depende de las alarmas/IRQ del núcleo 0
    for (uint8_t m = 0; m < N_MOT; m++) {
        substep_update(&g_ss[m], m);
        const uint32_t paso = g_ss[m].raw_step;
        d[m] = (int32_t)ENC_SIGNO[m] * (int32_t)(paso - paso_prev[m]);
        paso_prev[m] = paso;
        g_rpm_ss[m] = (float)ENC_SIGNO[m] * (float)g_ss[m].speed * g_rpm_por_subpaso;
    }
}

// ============================ UTILIDADES ===============================
static inline float saturar(float u) {          // saturación de 12 bits con signo
    if (u >  (float)PWM_MAX) return  (float)PWM_MAX;
    if (u < -(float)PWM_MAX) return -(float)PWM_MAX;
    return u;
}

// ==================== FILTRO 1: MEDIA MÓVIL (sobre cuentas) ==============
typedef struct {
    int32_t buf[FILTRO_MAX];
    int32_t suma;
    uint8_t idx, n, M;
} mm_t;

static void mm_reiniciar(mm_t *m) {
    for (int i = 0; i < FILTRO_MAX; i++) m->buf[i] = 0;
    m->suma = 0;
    m->idx = 0;
    m->n = 0;
}

static void mm_config(mm_t *m, int M) {
    if (M < 1) M = 1;
    if (M > FILTRO_MAX) M = FILTRO_MAX;
    m->M = (uint8_t)M;
    mm_reiniciar(m);
}

static inline float mm_paso(mm_t *m, int32_t cuentas) {
    m->suma += cuentas - m->buf[m->idx];
    m->buf[m->idx] = cuentas;
    if (++m->idx == m->M) m->idx = 0;
    if (m->n < m->M) m->n++;
    return (float)m->suma * (g_rpm_por_cuenta / (float)m->n);
}

// ============ MODELO DIRECTO (VIRTUAL): FOPDT discretizado con ZOH =======
#define VIRT_N 32       // potencia de 2: historial circular de u_T
typedef struct {
    float y, a, b0, b1;
    uint8_t d, idx;
    float h[VIRT_N];
} virt_t;

static void virt_config(virt_t *v, const motor_par_t *p) {
    const float r = p->tm * g_inv_ts;
    float dd = floorf(r);
    float frac = r - dd;
    if (dd > (float)(VIRT_N - 3)) { dd = (float)(VIRT_N - 3); frac = 0.0f; }
    const float e = expf(-(1.0f - frac) * g_ts_s / p->tau);
    v->a  = expf(-g_ts_s / p->tau);
    v->b0 = p->k * (1.0f - e);
    v->b1 = p->k * (e - v->a);
    v->d  = (uint8_t)dd;
}

// Estado inicial en régimen para una salida y0 (historial = y0 / K)
static void virt_semilla(virt_t *v, const motor_par_t *p, float y0) {
    v->y = y0;
    for (int i = 0; i < VIRT_N; i++) v->h[i] = y0 / p->k;
    v->idx = 0;
}

// u_prev = u_T[k-1] (el PWM que se aplicó en el periodo que acaba de medirse)
static inline float virt_paso(virt_t *v, float u_prev) {
    v->idx = (uint8_t)((v->idx + 1u) & (VIRT_N - 1));
    v->h[v->idx] = u_prev;
    const float u0 = v->h[(uint8_t)(v->idx - v->d) & (VIRT_N - 1)];
    const float u1 = v->h[(uint8_t)(v->idx - v->d - 1u) & (VIRT_N - 1)];
    v->y = v->a * v->y + v->b0 * u0 + v->b1 * u1;
    return v->y;
}

// ================================ PID ==================================
typedef struct {
    float kp, ti, td;
    float integral, d_filtrada, y_prev;
    bool  primero;
} pid_ctl_t;

static void pid_reiniciar(pid_ctl_t *c) {
    c->integral = 0.0f;
    c->d_filtrada = 0.0f;
    c->y_prev = 0.0f;
    c->primero = true;
}

static void pid_iniciar(pid_ctl_t *c, const motor_par_t *p) {
    c->kp = p->kp;
    c->ti = p->ti;
    c->td = p->td;
    pid_reiniciar(c);
}

// e = error global [RPM], y = RPM realimentada. Devuelve u2 saturado (SAT-2). Anti-windup por
// integración condicional.
static float pid_paso(pid_ctl_t *c, float e, float y) {
    const float p = c->kp * e;
    if (c->primero) {
        c->y_prev = y;
        c->primero = false;
    }
    const float d_cruda = -c->kp * c->td * (y - c->y_prev) * g_inv_ts;
    const float alfa = c->td / (c->td + PID_N * g_ts_s);
    c->d_filtrada = alfa * c->d_filtrada + (1.0f - alfa) * d_cruda;
    c->y_prev = y;

    const float i_nuevo = (c->ti > 1e-4f) ? c->integral + c->kp * g_ts_s / c->ti * e : c->integral;
    const float u_sin_sat = p + i_nuevo + c->d_filtrada;
    const float u = saturar(u_sin_sat);
    const bool empuja_sat = (u_sin_sat >  (float)PWM_MAX && e > 0.0f) ||
                            (u_sin_sat < -(float)PWM_MAX && e < 0.0f);
    if (!empuja_sat) c->integral = i_nuevo;
    return u;
}

// ============================ NEURONA ADALINE ===========================
typedef struct {
    float w[N_PESOS], x[N_PESOS];
    float e1, e2, alfa;
    bool  aprende;
    bool  normalizado;    // false = LMS clásico, true = NLMS
    bool  usa_sesgo;      // x0 = 1 o x0 = 0
    bool  w3_fijo;        // peso de u_T[k-1] (w[4]) fijo en 1 y sin aprender
    uint32_t semilla;
} adaline_t;

static float rnd_signed(adaline_t *a) {
    uint32_t s = a->semilla;
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    a->semilla = s;
    return ((float)(s >> 8) * (2.0f / 16777215.0f)) - 1.0f;
}

static void adaline_reiniciar(adaline_t *a) {
    for (int i = 0; i < N_PESOS; i++) {
        a->w[i] = W_INIT_AMP * rnd_signed(a);
        a->x[i] = 0.0f;
    }
    if (a->w3_fijo) a->w[4] = 1.0f;
    a->x[0] = 1.0f;
    a->e1 = a->e2 = 0.0f;
}

static void adaline_iniciar(adaline_t *a, uint8_t id) {
    a->alfa = ALFA_INICIAL;
    a->aprende = APRENDE_INICIAL;
    a->normalizado = false;
    a->usa_sesgo = true;
    a->w3_fijo = false;
    a->semilla = 2463534242u ^ (uint32_t)time_us_32() ^ (0x9E3779B9u * (uint32_t)(id + 1u));
    if (a->semilla == 0) a->semilla = 1;
    adaline_reiniciar(a);
}

// 1) X = sum(Wi*xi), u3 = X*PWM_MAX (f(x)=x), SAT-3 | 2) Wi += alfa*e*xi (no aprende si satura contra el error)
static float adaline_paso(adaline_t *a, float e, float u_t_prev) {
    a->x[0] = a->usa_sesgo ? 1.0f : 0.0f;
    a->x[1] = e * INV_RPM_ESC;
    a->x[2] = a->e1 * INV_RPM_ESC;
    a->x[3] = a->e2 * INV_RPM_ESC;
    a->x[4] = u_t_prev * INV_PWM_MAX;

    float X = 0.0f;
    for (int i = 0; i < N_PESOS; i++) X += a->w[i] * a->x[i];
    const float u_sin_sat = X * (float)PWM_MAX;
    const float u = saturar(u_sin_sat);

    const bool empuja_sat = (u_sin_sat >  (float)PWM_MAX && e > 0.0f) ||
                            (u_sin_sat < -(float)PWM_MAX && e < 0.0f);
    if (a->aprende && !empuja_sat) {
        float paso = a->alfa;
        if (a->normalizado) {
            float n2 = ADA_EPS;
            for (int i = 0; i < N_PESOS; i++) n2 += a->x[i] * a->x[i];
            paso /= n2;
        }
        const float k = paso * a->x[1];
        const int n_act = a->w3_fijo ? N_PESOS - 1 : N_PESOS;
        for (int i = 0; i < n_act; i++) {
            float w = a->w[i] + k * a->x[i];
            if (w >  W_LIM) w =  W_LIM;
            if (w < -W_LIM) w = -W_LIM;
            a->w[i] = w;
        }
    }
    a->e2 = a->e1;
    a->e1 = e;
    return u;
}

// ================= CONTROLADOR EN PARALELO (UNO POR MOTOR) ==============
typedef struct {
    uint8_t    id;
    mm_t       mm;
    pid_ctl_t  pid;
    adaline_t  ada;
    virt_t     vir;
    float g[3];             // G1 (M.I.M.), G2 (PID), G3 (Adaline); suman 1
    uint8_t fb;             // realimentación: 0 = media móvil, 1 = promedio real-virtual, 2 = subpasos (PIO)
    float u_prev;           // u_T[k-1]
    // última muestra (telemetría)
    float ref, u, err;
    float rpm, rpm_mm, rpm_v, rpm_rv, rpm_ss, rpm_f;
    float a1, a2, a3;
    float pos;              // posición angular [grados]
} ctl_t;

static ctl_t g_ctl[N_MOT];  // estáticos: no ocupan la pila de 2 kB

// Parámetros de cada motor que sobreviven a ctl_iniciar() y se guardan en flash
typedef struct { float g[3], kp, ti, td, alfa, w[N_PESOS]; uint8_t aprende, norm, sesgo, w3, fb, M, w_ok; } mcfg_t;
static mcfg_t g_mc[N_MOT];
static void mc_fabrica(void) {
    for (int m = 0; m < N_MOT; m++)
        g_mc[m] = (mcfg_t){{G1_INICIAL, G2_INICIAL, G3_INICIAL}, MOTOR_PAR[m].kp, MOTOR_PAR[m].ti, MOTOR_PAR[m].td,
                           ALFA_INICIAL, {0}, APRENDE_INICIAL, 0, 1, 0, 0, FILTRO_N, 0};
}
static void mc_capturar(const ctl_t *c) {
    mcfg_t *k = &g_mc[c->id];
    for (int i = 0; i < 3; i++) k->g[i] = c->g[i];
    k->kp = c->pid.kp; k->ti = c->pid.ti; k->td = c->pid.td; k->alfa = c->ada.alfa;
    k->aprende = c->ada.aprende; k->norm = c->ada.normalizado; k->sesgo = c->ada.usa_sesgo;
    k->w3 = c->ada.w3_fijo; k->fb = c->fb; k->M = c->mm.M;
}

static bool ctl_ganancias(ctl_t *c, float g1, float g2, float g3) {
    g1 = fmaxf(0.0f, g1);
    g2 = fmaxf(0.0f, g2);
    g3 = fmaxf(0.0f, g3);
    const float s = g1 + g2 + g3;
    if (!(s > 1e-6f)) return false;
    const float inv = 1.0f / s;
    c->g[0] = g1 * inv;
    c->g[1] = g2 * inv;
    c->g[2] = g3 * inv;
    return true;
}

static void ctl_reiniciar(ctl_t *c) {
    mm_reiniciar(&c->mm);
    pid_reiniciar(&c->pid);
    adaline_reiniciar(&c->ada);
    virt_config(&c->vir, &MOTOR_PAR[c->id]);
    virt_semilla(&c->vir, &MOTOR_PAR[c->id], 0.0f);
    c->u_prev = 0.0f;
    c->ref = c->u = c->err = 0.0f;
    c->rpm = c->rpm_mm = c->rpm_v = c->rpm_rv = c->rpm_ss = c->rpm_f = 0.0f;
    c->a1 = c->a2 = c->a3 = 0.0f;
    if (g_mc[c->id].w_ok) memcpy(c->ada.w, g_mc[c->id].w, sizeof c->ada.w);
}

// Tras cambiar Ts / ppr: recalcula el modelo virtual y limpia los filtros,
// conservando integrador, pesos de la Adaline y posición.
static void ctl_recalibrar(ctl_t *c) {
    virt_config(&c->vir, &MOTOR_PAR[c->id]);
    virt_semilla(&c->vir, &MOTOR_PAR[c->id], c->rpm_f);
    mm_reiniciar(&c->mm);
    c->pid.primero = true;
}

static void ctl_iniciar(ctl_t *c, uint8_t id) {
    c->id = id;
    const mcfg_t *k = &g_mc[id];
    pid_iniciar(&c->pid, &MOTOR_PAR[id]);
    c->pid.kp = k->kp; c->pid.ti = k->ti; c->pid.td = k->td;
    adaline_iniciar(&c->ada, id);
    c->ada.alfa = k->alfa; c->ada.aprende = k->aprende; c->ada.normalizado = k->norm;
    c->ada.usa_sesgo = k->sesgo; c->ada.w3_fijo = k->w3;
    mm_config(&c->mm, k->M);
    ctl_ganancias(c, k->g[0], k->g[1], k->g[2]);
    c->fb = k->fb;
    c->pos = 0.0f;
    ctl_reiniciar(c);
}

// V5: complemento anticipativo del M.I.M., solo durante seguimiento valido.
// Coeficientes iniciales conservadores; no son una identificacion estatica nueva.
// PWM firmado, sin sesgo de friccion ni impulso al cruzar cero.
#define V5_FF_MAX 350.0f
static const float V5_FF_KV[N_MOT] = {0.2796f, 0.2960f};
static float v5_ff(uint8_t id, float ref, bool habilitado) {
    if (!habilitado) return 0.0f;
    return fmaxf(-V5_FF_MAX, fminf(V5_FF_MAX, V5_FF_KV[id] * ref));
}

// Un paso del lazo completo del motor. Devuelve u_T[k] con signo y saturado.
static float ctl_paso(ctl_t *c, float ref, int32_t cuentas, bool ff_habilitado) {
    c->ref = ref;
    c->pos += (float)cuentas * g_grados_por_cuenta;                 // posición angular
    c->rpm    = (float)cuentas * g_rpm_por_cuenta;                  // RPM sin filtrar
    c->rpm_mm = mm_paso(&c->mm, cuentas);                           // filtro 1: media móvil
    c->rpm_v  = virt_paso(&c->vir, c->u_prev);                      // modelo directo (virtual)
    c->rpm_rv = 0.5f * (c->rpm + c->rpm_v);                         // filtro 2: promedio real-virtual
    c->rpm_ss = g_rpm_ss[c->id];                                    // filtro 3: velocidad por subpasos (PIO)
    c->rpm_f  = (c->fb == 2) ? c->rpm_ss : (c->fb == 1) ? c->rpm_rv : c->rpm_mm;   // RPM_F realimentada

    const float e = ref - c->rpm_f;
    c->err = e;

    const float u1 = saturar(MOTOR_PAR[c->id].inv_b0 * ref);        // M.I.M. -> SAT-1
    const float u2 = pid_paso(&c->pid, e, c->rpm_f);                // PID -> SAT-2
    const float u3 = adaline_paso(&c->ada, e, c->u_prev);           // Adaline -> SAT-3

    c->a1 = c->g[0] * u1 + v5_ff(c->id, ref, ff_habilitado); // M.I.M. + complemento V5
    c->a2 = c->g[1] * u2;
    c->a3 = c->g[2] * u3;
    const float u = saturar(c->a1 + c->a2 + c->a3);                 // SAT total (12 bits)
    c->u = u;
    c->u_prev = u;
    return u;
}

// ===================== ESTADO DEL SEGUIDOR PARA TELEMETRÍA ==================
typedef struct {
    float   pos;            // posición de la línea [mm]
    uint8_t est;            // SENS_*
    float   e, giro, vbase; // error normalizado, giro [RPM], velocidad lineal [RPM]
    uint8_t fase;           // 0 sigue, 1 inercia, 2 búsqueda, 3 parada
    uint8_t zona;
} seg_tel_t;
static seg_tel_t g_stel;
static float g_ntel[3];     // copia de los pesos de la neurona para telemetría

static void tel_regleta(void) {
    sens_dato_t d;
    if (sens_leer(&d)) { g_stel.pos = d.pos; g_stel.est = d.estado; }
}

// ============================== TELEMETRÍA ==============================
static const char *const CAMPOS[] = {"ref", "rpm", "rpmf", "u", "err", "a1", "a2", "a3",
                                     "w0", "w1", "w2", "w3", "w4", "mm", "rv", "virt", "pos", "ss"};

static void imprimir_cabecera(void) {
    cprintf("k");
    for (uint8_t m = 0; m < N_MOT; m++)
        for (size_t i = 0; i < sizeof(CAMPOS) / sizeof(CAMPOS[0]); i++)
            cprintf(",%s_%u", CAMPOS[i], (unsigned)(m + 1));
    cprintf(",lpos,lest,elin,giro,vbase,fase,zona,nw0,nw1,nw2\n");
}

static void imprimir_muestra(uint32_t n) {
    tel_regleta();
    cprintf("%lu", (unsigned long)n);
    for (uint8_t m = 0; m < N_MOT; m++) {
        const ctl_t *c = &g_ctl[m];
        cprintf(",%.0f,%.1f,%.1f,%.0f,%.1f,%.0f,%.0f,%.0f,%.4f,%.4f,%.4f,%.4f,%.4f,%.1f,%.1f,%.1f,%.1f,%.1f",
               (double)c->ref, (double)c->rpm, (double)c->rpm_f, (double)c->u, (double)c->err,
               (double)c->a1, (double)c->a2, (double)c->a3,
               (double)c->ada.w[0], (double)c->ada.w[1], (double)c->ada.w[2],
               (double)c->ada.w[3], (double)c->ada.w[4],
               (double)c->rpm_mm, (double)c->rpm_rv, (double)c->rpm_v, (double)c->pos, (double)c->rpm_ss);
    }
    cprintf(",%.1f,%u,%.3f,%.0f,%.0f,%u,%u,%.3f,%.3f,%.3f\n", (double)g_stel.pos, (unsigned)g_stel.est, (double)g_stel.e,
            (double)g_stel.giro, (double)g_stel.vbase, (unsigned)g_stel.fase,
            (unsigned)g_stel.zona, (double)g_ntel[0], (double)g_ntel[1], (double)g_ntel[2]);
}

static void imprimir_config(void) {
    imprimir_cfg();
    for (uint8_t m = 0; m < N_MOT; m++) {
        const ctl_t *c = &g_ctl[m];
        cprintf("# M%u G1(MIM)=%.3f G2(PID)=%.3f G3(Adaline)=%.3f | Kp=%.3f Ti=%.4f Td=%.4f | alfa=%.4f | mm_M=%u | realim=%s\n",
               (unsigned)(m + 1), (double)c->g[0], (double)c->g[1], (double)c->g[2],
               (double)c->pid.kp, (double)c->pid.ti, (double)c->pid.td, (double)c->ada.alfa,
               (unsigned)c->mm.M, NOMBRE_FB[c->fb]);
    }
}

// ============================== COMANDOS ================================
static void comando_motor(uint8_t m, char cmd, char *arg, float *ref) {
    ctl_t *c = &g_ctl[m];
    switch (cmd) {
        case 'R': ctl_reiniciar(c); return;
        case 'W': g_mc[m].w_ok = 0; adaline_reiniciar(&c->ada); return;
        case 'Z': c->pos = 0.0f; return;
        default: break;
    }
    char *fin = NULL;
    const float v = strtof(arg, &fin);
    if (fin == arg) return;                         // sin número
    switch (cmd) {
        case 'S': *ref = fmaxf(-REF_LIM, fminf(REF_LIM, v));      break;
        case 'K': c->pid.kp = fmaxf(0.0f, v);                     break;
        case 'I': c->pid.ti = fmaxf(0.0f, v);                     break;
        case 'D': c->pid.td = fmaxf(0.0f, v);                     break;
        case 'A': c->ada.alfa = fmaxf(0.0f, fminf(ALFA_MAX, v));  break;
        case 'L': c->ada.aprende = (v != 0.0f);                   break;
        case 'N': c->ada.normalizado = (v != 0.0f);               break;
        case 'V': c->ada.usa_sesgo   = (v != 0.0f);               break;
        case 'U': 
            c->ada.w3_fijo = (v != 0.0f);
            if (c->ada.w3_fijo) c->ada.w[4] = 1.0f;
            break;
        case 'F': {
            int f = (int)(v + 0.5f);
            if (f < 0) f = 0;
            if (f > 2) f = 2;
            c->fb = (uint8_t)f;
            cprintf("# M%u realim=%s\n", (unsigned)(m + 1), NOMBRE_FB[f]);
            break;
        }
        case 'M':
            mm_config(&c->mm, (int)(v + 0.5f));
            cprintf("# M%u mm_M=%u\n", (unsigned)(m + 1), (unsigned)c->mm.M);
            break;
        case 'G': {
            float g2 = 0.0f, g3 = 0.0f;
            if (*fin == ',') {
                g2 = strtof(fin + 1, &fin);
                if (*fin == ',') g3 = strtof(fin + 1, NULL);
            }
            if (ctl_ganancias(c, v, g2, g3))
                cprintf("# M%u G1=%.3f G2=%.3f G3=%.3f\n", (unsigned)(m + 1),
                       (double)c->g[0], (double)c->g[1], (double)c->g[2]);
            break;
        }
        case 'X': {                                       // <m>X<i>,<valor>: fija un peso de la Adaline
            const int i = (int)v;
            if (i >= 0 && i < N_PESOS && *fin == ',') {
                c->ada.w[i] = fmaxf(-W_LIM, fminf(W_LIM, strtof(fin + 1, NULL)));
                memcpy(g_mc[m].w, c->ada.w, sizeof c->ada.w); g_mc[m].w_ok = 1;
            }
            break;
        }
        default: break;
    }
    mc_capturar(c);
}

// ============================ SEGUIDOR: PARÁMETROS ==========================
#define MOTOR_IZQ 0            // motor 1 = rueda izquierda, motor 2 = rueda derecha (si no, usar GS-1)
#define MOTOR_DER 1
#define F_SIGUE   0
#define F_INERCIA 1
#define F_BUSQUEDA 2
#define F_PARADA  3

typedef struct {
    float v_set;                // velocidad lineal de crucero [RPM]
    float v_min;                // piso del perfil dinámico [RPM]
    float k_curv;               // v_base = v_set - k_curv*|giro| (0 = velocidad fija)
    float kp[3], ki[3], kd[3];  // PID por zona (centro, media, extremo): e = pos/45  ->  giro [RPM]
    float lim1, lim3, mezcla;   // fronteras |pos| [mm] y ancho de transición suave
    float acel;                 // rampa de subida de v_base [RPM/s]
    float v_lim;                // límite de consigna por rueda [RPM]
    float signo;                // +1: giro>0 gira a la derecha (rueda izquierda más rápida)
    float v_busq;               // RPM de pivote en la fase de búsqueda
    float t_inercia_ms;         // fase 1: mantiene el ultimo giro y desacelera gradualmente
    float t_busqueda_ms;        // fase 2: pivota hacia el lado por donde salió la línea; después, parada
    float banda;                // banda muerta de |e| para actualizar el último error válido
} seg_par_t;
// Valores iniciales CONSERVADORES: hay que sintonizarlos en la pista.
static uint8_t g_plan = 4;
static float g_mid = 1100.0f, g_acc4 = 6000.0f, g_dec4 = 10000.0f, g_rect4 = 40.0f, g_pred4 = 35.0f; // 1 original, 2 constante, 3 dinamico; solo en reposo
static seg_par_t g_seg = {1500.0f, 800.0f, 0.03f, {60,360,640}, {2,20,50}, {5,35,45}, 12.0f, 36.0f, 6.0f, 3200.0f, REF_LIM, +1.0f,
                          300.0f, 60.0f, 15000.0f, 0.05f};

static void imprimir_plan(void) {
    cprintf("# PLAN plan=%u mid=%.0f acc4=%.0f dec4=%.0f rect4=%.0f pred4=%.0f\n", (unsigned)g_plan, (double)g_mid, (double)g_acc4, (double)g_dec4, (double)g_rect4, (double)g_pred4);
}
static void imprimir_seg(void) {
    cprintf("# SEG v=%.0f vmin=%.0f kcurv=%.3f | acel=%.0f vlim=%.0f signo=%+.0f | "
            "pivote=%.0f inercia=%.0f ms busqueda=%.0f ms banda=%.2f\n",
            (double)g_seg.v_set, (double)g_seg.v_min, (double)g_seg.k_curv,
            (double)g_seg.acel, (double)g_seg.v_lim, (double)g_seg.signo,
            (double)g_seg.v_busq, (double)g_seg.t_inercia_ms, (double)g_seg.t_busqueda_ms, (double)g_seg.banda);
}

// ======================= NEURONA DE ADAPTACIÓN DEL SEGUIDOR =======================
// Una neurona lineal (ADALINE, aprendizaje NLMS) en paralelo con el PID de posición:
//     giro = sg * ( Kp*e + Ki*I + Kd*de  +  ESC * (w0*e + w1*de_n + w2) )
// entradas x = [e, 0.1*de, 0.2]  (error, su derivada y un sesgo). Los pesos arrancan en 0 (= solo PID) y se
// ajustan en línea para reducir el error de seguimiento: si tras actuar el error sigue del mismo signo que
// la entrada que lo causó, el peso crece (más ganancia / más anticipación / corrige el sesgo de la pista);
// si se pasa al otro lado, el peso baja. Los pesos NO se reinician al volver a arrancar: siguen aprendiendo
// vuelta tras vuelta (hasta apagar o GR). Limitados, con olvido muy lento y sin aprender si el giro satura.
#define NEU_ESC   100.0f        // RPM de giro por unidad de salida de la neurona
#define NEU_OLVIDO 0.0001f      // por paso de 25 ms (constante de tiempo ~ 250 s)
static float g_wmax = 0.5f;     // límite de w_e y w_de (el sesgo usa la cuarta parte)
typedef struct { float w[3]; float x[3]; float mu; bool x_val; } neurona_t;
static neurona_t g_neu = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, 0.002f, false};
static float neurona_paso(neurona_t *n, float e, float de, bool puede_aprender) {
    if (n->x_val && puede_aprender && n->mu > 0.0f) {
        const float norm = 0.05f + n->x[0] * n->x[0] + n->x[1] * n->x[1] + n->x[2] * n->x[2];
        for (int i = 0; i < 3; i++) {
            float w = n->w[i] * (1.0f - NEU_OLVIDO) + n->mu * e * n->x[i] / norm;
            const float tope = (i == 2) ? 0.25f * g_wmax : g_wmax;
            n->w[i] = fmaxf(-tope, fminf(tope, w));
        }
    }
    n->x[0] = e; n->x[1] = 0.1f * de; n->x[2] = 0.2f;
    n->x_val = true;
    return NEU_ESC * (n->w[0] * n->x[0] + n->w[1] * n->x[1] + n->w[2] * n->x[2]);
}
static void imprimir_neu(void) {
    cprintf("# NEU mu=%.4f | w_e=%.3f w_de=%.3f w_sesgo=%.3f  (GU<mu> 0=apagada, GR=reiniciar pesos)\n",
            (double)g_neu.mu, (double)g_neu.w[0], (double)g_neu.w[1], (double)g_neu.w[2]);
}

// ============================ ZONAS Y MEMORIA FLASH ============================
static void imprimir_todo(void) {
    imprimir_seg(); imprimir_neu();
    for (int z = 0; z < 3; z++)
        cprintf("# ZON z=%d kp=%.2f ki=%.2f kd=%.2f\n", z + 1, (double)g_seg.kp[z], (double)g_seg.ki[z], (double)g_seg.kd[z]);
    cprintf("# LIM l1=%.1f l3=%.1f mez=%.1f wmax=%.3f\n", (double)g_seg.lim1, (double)g_seg.lim3, (double)g_seg.mezcla, (double)g_wmax);
    for (int m = 0; m < N_MOT; m++) {
        const mcfg_t *k = &g_mc[m];
        cprintf("# MOT m=%d g1=%.4f g2=%.4f g3=%.4f kp=%.4f ti=%.5f td=%.5f alfa=%.5f apr=%d nor=%d ses=%d w3=%d fb=%d M=%d\n",
                m + 1, (double)k->g[0], (double)k->g[1], (double)k->g[2], (double)k->kp, (double)k->ti, (double)k->td,
                (double)k->alfa, k->aprende, k->norm, k->sesgo, k->w3, k->fb, k->M);
    }
}
#define CFG_MAGIC 0x53454738u // V7: no cargar perfiles antiguos
#define CFG_OFFSET (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)     // último sector
typedef struct { uint32_t magic, size; uint32_t plan; float mid, acc4, dec4, rect4, pred4; seg_par_t seg; float w[3], mu, wmax, ppr; uint32_t ts_us; mcfg_t mot[N_MOT]; uint32_t crc; } flash_cfg_t;
static uint32_t cfg_suma(const flash_cfg_t *f) {
    const uint8_t *p = (const uint8_t *)f; uint32_t h = 2166136261u;
    for (size_t i = 0; i < offsetof(flash_cfg_t, crc); i++) h = (h ^ p[i]) * 16777619u;
    return h;
}
static union { flash_cfg_t f; uint8_t pag[2 * FLASH_PAGE_SIZE]; } g_fbuf;
_Static_assert(sizeof(flash_cfg_t) <= 2 * FLASH_PAGE_SIZE, "config demasiado grande");
static void flash_escribir(void *arg) {
    (void)arg;
    flash_range_erase(CFG_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(CFG_OFFSET, g_fbuf.pag, sizeof g_fbuf.pag);
}
static void flash_guardar(void) {
    if (g_modo != MODO_REPOSO) { cprintf("# FLASH: detenga el robot antes de guardar\n"); return; }
    memset(&g_fbuf, 0, sizeof g_fbuf);
    flash_cfg_t *f = &g_fbuf.f;
    for (int m = 0; m < N_MOT; m++) { memcpy(g_mc[m].w, g_ctl[m].ada.w, sizeof g_mc[m].w); g_mc[m].w_ok = 1; }
    f->plan = g_plan; f->mid = g_mid; f->acc4 = g_acc4; f->dec4 = g_dec4; f->rect4 = g_rect4; f->pred4 = g_pred4;
    f->magic = CFG_MAGIC; f->size = sizeof *f; f->seg = g_seg;
    memcpy(f->w, g_neu.w, sizeof f->w); f->mu = g_neu.mu; f->wmax = g_wmax;
    f->ppr = g_ppr_base; f->ts_us = g_ts_us; memcpy(f->mot, g_mc, sizeof g_mc);
    f->crc = cfg_suma(f);
    const int r = flash_safe_execute(flash_escribir, NULL, 500);
    const bool ok = r == PICO_OK && memcmp((const void *)(XIP_BASE + CFG_OFFSET), f, sizeof *f) == 0;
    cprintf(ok ? "# FLASH: guardado OK\n" : "# FLASH: ERROR al guardar\n");
}
static bool flash_cargar(void) {
    const flash_cfg_t *f = (const flash_cfg_t *)(XIP_BASE + CFG_OFFSET);
    if (f->magic != CFG_MAGIC || f->size != sizeof *f || f->crc != cfg_suma(f)) return false;
    g_plan = (f->plan >= 1 && f->plan <= 4) ? f->plan : 4; g_mid = f->mid; g_acc4 = f->acc4; g_dec4 = f->dec4; g_rect4 = f->rect4; g_pred4 = f->pred4;
    g_seg = f->seg; memcpy(g_neu.w, f->w, sizeof f->w); g_neu.mu = f->mu; g_wmax = f->wmax;
    g_ppr_base = f->ppr; g_ts_us = f->ts_us; memcpy(g_mc, f->mot, sizeof g_mc);
    config_recalcular();
    return true;
}

// ====================== CAJA NEGRA: última corrida (RAM -> flash al detenerse) ======================
// Cada muestra (una por periodo de control) guarda lo necesario para evaluar la corrida sin el robot:
//   pos [0.1 mm] | giro, vb (velocidad base ya con rampa y desaturación), vbo (objetivo antes de la rampa) [RPM]
//   ref/rpm/u de cada rueda | pesos de la neurona (x60) | fase, zona, est (0 sin cal, 1 línea, 2 perdida, 3 regleta vieja)
//   flags: b0 u1 saturado, b1 u2 saturado, b2 giro saturado, b3 v_base recortada por desaturación, b4 neurona congelada
//   L[16]: intensidad de línea de los 16 sensores / 4 (0..255) -> permite comparar interpoladores/centroide a posteriori
// Además la cabecera guarda los parámetros con los que se hizo la corrida.
static inline uint32_t log_div(void) {     // 1 muestra registrada cada ~25 ms
    uint32_t k = (25000u + g_ts_us / 2u) / g_ts_us;
    return k ? k : 1u;
}
#define LOG_N 3600u                        // 90 s a 25 ms (una ronda); si dura más se conservan los últimos 90 s
#define LOG_MAGIC 0x4C4F4733u
#define LOG_FLAG_U1   0x01u
#define LOG_FLAG_U2   0x02u
#define LOG_FLAG_GIRO 0x04u
#define LOG_FLAG_VB   0x08u
#define LOG_FLAG_NEU  0x10u
typedef struct {
    int16_t pos, giro, vb, vbo, ref[2], rpm[2], u[2];
    int8_t  nw[3];
    uint8_t fase, zona, est, flags;
    uint8_t L[NUM_SENSORES];
} log_m_t;
_Static_assert(sizeof(log_m_t) == 44, "log_m_t debe medir 44 bytes");
typedef struct {
    uint32_t magic, n, head, ts_us;
    uint32_t plan, control_us; float mid, acc4, dec4, rect4, pred4;
    seg_par_t seg;                         // parámetros del seguidor durante la corrida
    float mu, wmax;                        // neurona
    float mg[N_MOT][3], mkp[N_MOT], mti[N_MOT], mtd[N_MOT];   // lazo de velocidad: G1/G2/G3, PID
    uint8_t mfb[N_MOT], mM[N_MOT];         // realimentación y media móvil
    log_m_t m[LOG_N];
} log_t;
#define LOG_BYTES (((sizeof(log_t) + FLASH_SECTOR_SIZE - 1u) / FLASH_SECTOR_SIZE) * FLASH_SECTOR_SIZE)
#define LOG_OFFSET (CFG_OFFSET - LOG_BYTES)
static union { log_t d; uint8_t raw[LOG_BYTES]; } g_log;
static bool g_log_nuevo = false;
static void log_iniciar(void) {
    g_log.d.magic = LOG_MAGIC; g_log.d.n = g_log.d.head = 0; g_log.d.ts_us = g_ts_us * log_div();
    g_log.d.plan = g_plan; g_log.d.control_us = g_ts_us; g_log.d.mid = g_mid; g_log.d.acc4 = g_acc4; g_log.d.dec4 = g_dec4; g_log.d.rect4 = g_rect4; g_log.d.pred4 = g_pred4;
    g_log.d.seg = g_seg; g_log.d.mu = g_neu.mu; g_log.d.wmax = g_wmax;
    for (int m = 0; m < N_MOT; m++) {
        for (int i = 0; i < 3; i++) g_log.d.mg[m][i] = g_mc[m].g[i];
        g_log.d.mkp[m] = g_mc[m].kp; g_log.d.mti[m] = g_mc[m].ti; g_log.d.mtd[m] = g_mc[m].td;
        g_log.d.mfb[m] = g_mc[m].fb; g_log.d.mM[m] = (uint8_t)g_mc[m].M;
    }
}
static int8_t log_i8(float x) { return (int8_t)fmaxf(-127.0f, fminf(127.0f, x)); }
static void log_agregar(float pos, float giro, float vb, float vbo, uint8_t fase, uint8_t zona, uint8_t est,
                        uint8_t flags, const uint16_t *L) {
    log_m_t *m = &g_log.d.m[g_log.d.head];
    m->pos = (int16_t)(pos * 10.0f); m->giro = (int16_t)giro; m->vb = (int16_t)vb; m->vbo = (int16_t)vbo;
    for (int i = 0; i < 2; i++) {
        m->ref[i] = (int16_t)g_ctl[i].ref; m->rpm[i] = (int16_t)g_ctl[i].rpm_f; m->u[i] = (int16_t)g_ctl[i].u;
    }
    for (int i = 0; i < 3; i++) m->nw[i] = log_i8(g_neu.w[i] * 60.0f);
    m->fase = fase; m->zona = zona; m->est = est; m->flags = flags;
    for (int i = 0; i < NUM_SENSORES; i++) m->L[i] = (uint8_t)(L[i] >> 2 > 255u ? 255u : (L[i] >> 2));
    g_log.d.head = (g_log.d.head + 1u) % LOG_N;
    if (g_log.d.n < LOG_N) g_log.d.n++;
    g_log_nuevo = true;
}
static void log_sector(void *arg) {
    const uint32_t o = (uint32_t)(uintptr_t)arg;
    flash_range_erase(LOG_OFFSET + o, FLASH_SECTOR_SIZE);
    flash_range_program(LOG_OFFSET + o, g_log.raw + o, FLASH_SECTOR_SIZE);
}
static void log_guardar(void) {            // solo con los motores detenidos; LED3 apagado mientras graba
    if (!g_log_nuevo) return;
    gpio_put(PIN_LED3, 0);
    bool ok = true;
    for (uint32_t o = 0; o < LOG_BYTES && ok; o += FLASH_SECTOR_SIZE)
        ok = flash_safe_execute(log_sector, (void *)(uintptr_t)o, 500) == PICO_OK;
    g_log_nuevo = false;
    gpio_put(PIN_LED3, 1);
    cprintf(ok ? "# LOG: corrida guardada\n" : "# LOG: ERROR al guardar la corrida\n");
}
static void log_cargar(void) {
    memcpy(g_log.raw, (const void *)(XIP_BASE + LOG_OFFSET), sizeof g_log.raw);
    if (g_log.d.magic != LOG_MAGIC || g_log.d.n > LOG_N || g_log.d.head >= LOG_N) memset(&g_log, 0, sizeof g_log);
}
static void log_enviar(void) {
    if (g_modo != MODO_REPOSO) return;
    const uint32_t n = g_log.d.n;
    cprintf("RH,%lu,%lu\n", (unsigned long)n, (unsigned long)g_log.d.ts_us);
    const seg_par_t *q = &g_log.d.seg;
    cprintf("RP,v=%.0f,vmin=%.0f,kcurv=%.3f,kp1=%.2f,kp2=%.2f,kp3=%.2f,ki1=%.2f,ki2=%.2f,ki3=%.2f,"
            "kd1=%.2f,kd2=%.2f,kd3=%.2f,lim1=%.1f,lim3=%.1f,mezcla=%.1f,acel=%.0f,vlim=%.0f,signo=%.0f,"
            "pivote=%.0f,inercia=%.0f,busqueda=%.0f,banda=%.2f,mu=%.4f,wmax=%.3f,ts_us=%lu,plan=%u,control_us=%lu,mid=%.0f,acc4=%.0f,dec4=%.0f,rect4=%.0f,pred4=%.0f\n",
            (double)q->v_set, (double)q->v_min, (double)q->k_curv,
            (double)q->kp[0], (double)q->kp[1], (double)q->kp[2], (double)q->ki[0], (double)q->ki[1], (double)q->ki[2],
            (double)q->kd[0], (double)q->kd[1], (double)q->kd[2], (double)q->lim1, (double)q->lim3, (double)q->mezcla,
            (double)q->acel, (double)q->v_lim, (double)q->signo, (double)q->v_busq, (double)q->t_inercia_ms,
            (double)q->t_busqueda_ms, (double)q->banda, (double)g_log.d.mu, (double)g_log.d.wmax,
            (unsigned long)g_log.d.ts_us, (unsigned)g_log.d.plan, (unsigned long)g_log.d.control_us, (double)g_log.d.mid, (double)g_log.d.acc4, (double)g_log.d.dec4, (double)g_log.d.rect4, (double)g_log.d.pred4);
    for (int m = 0; m < N_MOT; m++)
        cprintf("RM,m=%d,g1=%.3f,g2=%.3f,g3=%.3f,kp=%.4f,ti=%.5f,td=%.5f,fb=%u,M=%u\n", m + 1,
                (double)g_log.d.mg[m][0], (double)g_log.d.mg[m][1], (double)g_log.d.mg[m][2],
                (double)g_log.d.mkp[m], (double)g_log.d.mti[m], (double)g_log.d.mtd[m],
                (unsigned)g_log.d.mfb[m], (unsigned)g_log.d.mM[m]);
    for (uint32_t k = 0; k < n; k++) {
        const log_m_t *m = &g_log.d.m[(g_log.d.head + LOG_N - n + k) % LOG_N];
        const uint32_t t0 = time_us_32();                  // espera sitio en la cola para no perder líneas
        while ((TX_SZ - 1u) - (tx_head - tx_tail) < 360u && time_us_32() - t0 < 500000u) busy_wait_us(200);
        cprintf("R2,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u,%u,%u,%u", m->pos, m->giro, m->vb, m->vbo,
                m->ref[0], m->ref[1], m->rpm[0], m->rpm[1], m->u[0], m->u[1], m->nw[0], m->nw[1], m->nw[2],
                m->fase, m->zona, m->est, m->flags);
        for (int i = 0; i < NUM_SENSORES; i++) cprintf(",%u", (unsigned)m->L[i]);
        cprintf("\n");
    }
    cprintf("RF\n");
}

// s apunta al carácter siguiente a la 'G' (p. ej. "V800")
static void comando_seguidor(const char *s) {
    if (g_plan == 4 && g_modo == MODO_SEGUIR && s[0] != '?') return;
    if (s[0] == '?') { imprimir_todo(); imprimir_plan(); return; }
    if (s[0] == 'Q') {
        if (g_modo != MODO_REPOSO) { cprintf("# V7: cambiar plan solo en reposo\n"); return; }
        if (s[1] >= '1' && s[1] <= '4' && s[2] == '\0') g_plan = (uint8_t)(s[1] - '0');
        imprimir_plan(); return;
    }
    if (s[0] == 'L' && s[1] == '\0') { /* handled below */ }
    if (s[0] == 'W' && s[1] != '\0') return;
    if (s[0] == 'D' || s[0] == 'K' || s[0] == 'I' || s[0] == 'R' && s[1] != '\0' || s[0] == 'L' && s[1] != '\0') {
        if (g_modo != MODO_REPOSO) return;
        char *end; float x = strtof(s+1, &end);
        if (end == s+1 || *end || !isfinite(x)) return;
        switch(s[0]) {
            case 'D': g_mid = fmaxf(0,fminf(REF_LIM,x)); break;
            case 'K': g_acc4 = fmaxf(100,fminf(20000,x)); break;
            case 'I': g_dec4 = fmaxf(100,fminf(20000,x)); break;
            case 'R': g_rect4 = fmaxf(10,fminf(200,x)); break;
            case 'L': g_pred4 = fmaxf(0,fminf(80,x)); break;
        }
        imprimir_plan(); return;
    }
    if (s[0] == 'G') { flash_guardar(); return; }
    if (s[0] == 'W') { log_enviar(); return; }
    if (s[0] == 'L') {
        if (g_modo != MODO_REPOSO) return;
        if (flash_cargar()) for (int m = 0; m < N_MOT; m++) ctl_iniciar(&g_ctl[m], m);
        else cprintf("# FLASH: no hay datos guardados\n");
        imprimir_todo(); imprimir_plan(); return;
    }
    if (s[0] >= '1' && s[0] <= '3') {                          // G<zona><K|I|D><valor>
        const int z = s[0] - '1';
        if (!s[1] || !s[2]) return;
        const float x = fmaxf(0.0f, strtof(s + 2, NULL));
        if (s[1] == 'K') g_seg.kp[z] = x; else if (s[1] == 'I') g_seg.ki[z] = x; else if (s[1] == 'D') g_seg.kd[z] = x;
        return;
    }
    if (s[0] == 'R') { g_neu.w[0] = g_neu.w[1] = g_neu.w[2] = 0.0f; g_neu.x_val = false; imprimir_neu(); return; }
    char *fin = NULL;
    const float v = strtof(s + 1, &fin);
    if (fin == s + 1) return;
    switch (s[0]) {
        case 'V': g_seg.v_set  = fmaxf(0.0f, fminf(REF_LIM, v));        break;
        case 'N': g_seg.v_min  = fmaxf(0.0f, fminf(REF_LIM, v));        break;
        case 'C': g_seg.k_curv = fmaxf(0.0f, v);                        break;
        case 'F': g_seg.lim1   = fmaxf(3.0f, fminf(g_seg.lim3 - g_seg.mezcla, v)); return;
        case 'H': g_seg.lim3   = fmaxf(g_seg.lim1 + g_seg.mezcla, fminf(45.0f, v)); return;
        case 'O': g_seg.mezcla = fmaxf(0.5f, fminf(g_seg.lim3 - g_seg.lim1, v));    return;
        case 'J': g_wmax       = fmaxf(0.0f, fminf(2.0f, v));           return;
        case 'X': g_neu.w[0]   = fmaxf(-2.0f, fminf(2.0f, v)); imprimir_neu(); return;
        case 'Y': g_neu.w[1]   = fmaxf(-2.0f, fminf(2.0f, v)); imprimir_neu(); return;
        case 'Z': g_neu.w[2]   = fmaxf(-0.5f, fminf(0.5f, v)); imprimir_neu(); return;
        case 'A': g_seg.acel   = fmaxf(10.0f, v);                       break;
        case 'M': g_seg.v_lim  = fmaxf(0.0f, fminf(REF_LIM, v));        break;
        case 'S': g_seg.signo  = (v < 0.0f) ? -1.0f : 1.0f;             break;
        case 'P': g_seg.v_busq = fmaxf(0.0f, fminf(REF_LIM, v));        break;
        case 'T': g_seg.t_inercia_ms  = fmaxf(0.0f, v);                 break;
        case 'B': g_seg.t_busqueda_ms = fmaxf(g_seg.t_inercia_ms, v);   break;
        case 'E': g_seg.banda  = fmaxf(0.0f, fminf(1.0f, v));           break;
        case 'U': g_neu.mu     = fmaxf(0.0f, fminf(0.2f, v)); imprimir_neu(); return;
        default: return;
    }
    imprimir_seg();
}

// Atiende una línea completa. ref[] son los setpoints. Devuelve EV_CFG si cambió Ts/ppr.
static uint8_t atender_comando(float ref[N_MOT], char *buf, uint8_t len, bool permite_cfg) {
    if (len < 2) return 0;
    buf[len] = '\0';
    const char p = buf[0];

    if (p == 'G') { comando_seguidor(&buf[1]); return 0; }                 // ----- parámetros del seguidor

    if (p == 'T' || p == 'Q' || p == 'B') {                         // ----- globales
        char *fin = NULL;
        const float v = strtof(&buf[1], &fin);
        if (fin == &buf[1]) return 0;
        if (p == 'Q') {
            cprintf("# Q ignorado: el PIO decodifica siempre en x4\n");
            return 0;
        }
        if (!permite_cfg) {
            cprintf("# Config (T/Q/B) solo en reposo o en control manual\n");
            return 0;
        }
        if (p == 'T') {
            const float ms = fmaxf(TS_MIN_MS, fminf(TS_MAX_MS, v));
            g_ts_us = (uint32_t)(ms * 1000.0f + 0.5f);
        } else {
            g_ppr_base = fmaxf(1.0f, fminf(10000.0f, v));
        }
        config_recalcular();
        imprimir_cfg();
        return EV_CFG;
    }

    const uint8_t mask = (p == '1') ? 1u : (p == '2') ? 2u : (p == '*') ? 3u : 0u;   // ----- por motor
    if (!mask) return 0;
    for (uint8_t m = 0; m < N_MOT; m++)
        if (mask & (1u << m)) comando_motor(m, buf[1], &buf[2], &ref[m]);
    return 0;
}

typedef struct {
    char buf[40];
    uint8_t len;
} cmd_t;

// Procesa los caracteres pendientes. Devuelve banderas EV_*.
static uint8_t leer_comandos(float ref[N_MOT], cmd_t *cm, bool permite_cfg) {
    uint8_t ev = 0;
    if (bot_stop_seq != bot_stop_ack) {
        bot_stop_ack = bot_stop_seq;
        return EV_STOP;
    }
    int ch;
    while ((ch = rx_pop()) != PICO_ERROR_TIMEOUT) {
        if (ch == CMD_STOP) return EV_STOP;
        if (ch == '\n' || ch == '\r') {
            ev |= atender_comando(ref, cm->buf, cm->len, permite_cfg);
            cm->len = 0;
        } else if (cm->len < sizeof(cm->buf) - 1) {
            cm->buf[cm->len++] = (char)ch;
        }
    }
    return ev;
}

// ============================ PRUEBAS / CICLOS =========================
// Perfil REF_RPM x PERFIL_REPS en ambos motores a la vez. Devuelve false si se abortó.
static bool ciclo_control(void) {
    cmd_t cm = {{0}, 0};
    float ref_ign[N_MOT] = {0.0f, 0.0f};            // el setpoint lo marca el perfil
    float s_f[N_MOT] = {0}, s_mm[N_MOT] = {0}, s_rv[N_MOT] = {0}, s_ss[N_MOT] = {0}, s_raw[N_MOT] = {0};
    uint32_t n = 0;
    const uint32_t muestras_ref = T_ESCALON_US / g_ts_us;

    for (uint8_t m = 0; m < N_MOT; m++) {
        ctl_iniciar(&g_ctl[m], m);
        motor_set(m, 0, true);
    }
    imprimir_config();
    imprimir_cabecera();

    tick_iniciar();
    for (uint32_t rep = 0; rep < PERFIL_REPS; rep++) {
        for (size_t i = 0; i < N_REF; i++) {
            const float ref = REF_RPM[i];
            for (uint32_t j = 0; j < muestras_ref; j++, n++) {
                int32_t d[N_MOT];
                tick_esperar(d);
                if (leer_comandos(ref_ign, &cm, false) & EV_STOP) {
                    motores_parar();
                    cprintf("# Abortado\n");
                    return false;
                }
                float u[N_MOT];
                for (uint8_t m = 0; m < N_MOT; m++) u[m] = ctl_paso(&g_ctl[m], ref, d[m], false);
                for (uint8_t m = 0; m < N_MOT; m++) {
                    motor_aplicar(m, u[m]);
                    const ctl_t *c = &g_ctl[m];
                    s_f[m]   += fabsf(c->err);
                    s_mm[m]  += fabsf(ref - c->rpm_mm);
                    s_rv[m]  += fabsf(ref - c->rpm_rv);
                    s_ss[m]  += fabsf(ref - c->rpm_ss);
                    s_raw[m] += fabsf(ref - c->rpm);
                }
                imprimir_muestra(n);
            }
        }
    }
    motores_parar();

    cprintf("# Muestras: %lu\n", (unsigned long)n);
    for (uint8_t m = 0; m < N_MOT; m++) {
        const float inv = 1.0f / (float)n;
        cprintf("# M%u MAE: realimentada %.2f | media movil %.2f | real-virtual %.2f | subpasos %.2f | sin filtrar %.2f RPM\n",
               (unsigned)(m + 1), (double)(s_f[m] * inv), (double)(s_mm[m] * inv),
               (double)(s_rv[m] * inv), (double)(s_ss[m] * inv), (double)(s_raw[m] * inv));
    }
    cprintf("# Periodos excedidos: %lu\n", (unsigned long)excedidos);
    return true;
}

// Modo manual: lazo continuo; 'x' (sin Enter) detiene los motores y sale.
static bool modo_manual(void) {
    cmd_t cm = {{0}, 0};
    float ref[N_MOT] = {0.0f, 0.0f};
    uint32_t n = 0;

    for (uint8_t m = 0; m < N_MOT; m++) {
        ctl_iniciar(&g_ctl[m], m);
        motor_set(m, 0, true);
    }
    imprimir_config();
    imprimir_cabecera();

    tick_iniciar();
    for (;; n++) {
        int32_t d[N_MOT];
        tick_esperar(d);
        const uint8_t ev = leer_comandos(ref, &cm, true);
        if (ev & EV_STOP) {
            motores_parar();
            cprintf("# Abortado\n");
            return false;
        }
        if (ev & EV_CFG) {                          // cambió Ts / ppr
            for (uint8_t m = 0; m < N_MOT; m++) ctl_recalibrar(&g_ctl[m]);
            tick_iniciar();
            continue;                               // esta muestra se midió con la config anterior
        }
        float u[N_MOT];
        for (uint8_t m = 0; m < N_MOT; m++) u[m] = ctl_paso(&g_ctl[m], ref[m], d[m], false);
        for (uint8_t m = 0; m < N_MOT; m++) motor_aplicar(m, u[m]);
        imprimir_muestra(n);
    }
}

// ============================ SEGUIDOR DE LÍNEA =============================
// Cascada:  posición (regleta) --PID--> giro [RPM] --> consigna de cada rueda --> lazo de velocidad de cada motor
//   rueda izquierda = v_base + giro   |   rueda derecha = v_base - giro
// Desaturación con prioridad al giro: si v_base + |giro| supera el límite se recorta v_base, no el giro.
// Línea perdida: 0..t_inercia mantiene el último giro con v_base al 50 %; hasta t_busqueda pivota hacia el
// lado por donde salió; después frena y termina. Una regleta sin datos recientes también frena.
// V3: parametros experimentales, sin cambiar protocolo ni configuracion flash.
#define V4_PRED_S       0.020f
#define V4_ARCO_MS      90.0f
#define V4_DECEL_RPM_S  6500.0f
#define V4_ACEL_REC     4100.0f
#define V4_REC_MS       250000u
// V6: v_set es techo de recta; perfil continuo y confirmacion temporal.
#define V6_RECT_MS 80000u
#define V6_ACEL_RECT 4500.0f
#define V6_DECEL 8500.0f
typedef struct { uint64_t suma; uint32_t max, n; } v7_stat_t;
static void v7_stat(v7_stat_t *s, uint32_t x) {
    s->suma += x; s->n++; if (x > s->max) s->max = x;
}
static void v7_diag(const v7_stat_t *a, const v7_stat_t *b, const v7_stat_t *c, const v7_stat_t *d) {
    cprintf("# V7 PLAN=%u Ts=%lu us | ADC+pos avg/max=%lu/%lu | edad avg/max=%lu/%lu | control+PWM avg/max=%lu/%lu | periodo sensor avg/max=%lu/%lu | ticks tarde=%lu\n",
        (unsigned)g_plan, (unsigned long)g_ts_us,
        (unsigned long)(a->n?a->suma/a->n:0), (unsigned long)a->max,
        (unsigned long)(b->n?b->suma/b->n:0), (unsigned long)b->max,
        (unsigned long)(c->n?c->suma/c->n:0), (unsigned long)c->max,
        (unsigned long)(d->n?d->suma/d->n:0), (unsigned long)excedidos);
}
static bool modo_seguidor(void) {
    cmd_t cm = {{0}, 0};
    float ref_ign[N_MOT] = {0.0f, 0.0f};
    float ref[N_MOT];
    sens_dato_t sd;

    if (!sens_leer(&sd) || sd.estado == SENS_SIN_CAL) {
        cprintf("# Seguidor: calibre la regleta antes (v4 sobre blanco, v5 sobre negro)\n");
        return false;
    }
    if ((uint32_t)(time_us_32() - sd.t_us) > SENS_VIEJO_US) {
        cprintf("# Seguidor: la regleta no entrega datos recientes\n");
        return false;
    }

    for (uint8_t m = 0; m < N_MOT; m++) {
        ctl_iniciar(&g_ctl[m], m);
        motor_set(m, 0, true);
    }
    imprimir_config();
    imprimir_seg();
    imprimir_neu();
    imprimir_cabecera();
    g_neu.x_val = false;

    float integ = 0.0f, e_prev = 0.0f, d_filt = 0.0f, e_last = 0.0f;
    float giro_last = 0.0f, vb_rampa = 0.0f;
    float vb_perdida = 0.0f;
    uint32_t t_rec = 0;
    bool recuperando = false;
    uint32_t rect_desde = 0;
    bool rect_candidata = false, rect_estable = false;
    bool primero = true, perdida = false, neu_sat = false;
    uint32_t t_perdida = 0;
    uint8_t fase = F_SIGUE, zona = 1;
    memset(&g_stel, 0, sizeof g_stel);

    v7_stat_t adc_t = {0}, edad_t = {0}, ctl_ti = {0}, pub_t = {0};
    uint32_t prev_n = sd.n, prev_pub = sd.t_us;
    cprintf("# V7 PLAN=%u\n", (unsigned)g_plan);
    log_iniciar();
    tick_iniciar();
    for (uint32_t n = 0;; n++) {
        int32_t d[N_MOT];
        tick_esperar(d);
        if (leer_comandos(ref_ign, &cm, false) & EV_STOP) {
            motores_parar();
            cprintf("# Abortado\n");
            return false;
        }

        const uint32_t ctl_inicio = time_us_32();
        // ---- lectura de la regleta (última publicada por el núcleo 0)
        sens_dato_t nuevo;
        if (sens_leer(&nuevo)) sd = nuevo;
        const uint32_t ahora = time_us_32();
        if (sd.n != prev_n) {
            v7_stat(&adc_t, sd.adquisicion_us);
            v7_stat(&pub_t, (sd.t_us - prev_pub) / (uint32_t)(sd.n - prev_n));
            prev_n = sd.n; prev_pub = sd.t_us;
        }
        v7_stat(&edad_t, ahora - sd.t_us);
        const bool viejo = (uint32_t)(ahora - sd.t_us) > SENS_VIEJO_US;
        const bool linea = !viejo && sd.estado == SENS_OK;
        const float e = sd.pos * (1.0f / POS_MAX);
        const float sg = g_seg.signo;
        const float lim = g_seg.v_lim;
        float giro = 0.0f, vb = 0.0f;

        // ---- lazo externo y máquina de estados
        if (viejo) {
            fase = F_PARADA;
        } else if (linea) {
            if (perdida) { perdida = false; primero = true; integ = 0.0f; d_filt = 0.0f; g_neu.x_val = false; t_rec = ahora; recuperando = true; }
            fase = F_SIGUE;
            if (fabsf(e) > g_seg.banda) e_last = e;
            if (primero) { e_prev = e; primero = false; }
            const float d_raw = (e - e_prev) * g_inv_ts;
            e_prev = e;
            d_filt = 0.5f * d_filt + 0.5f * d_raw;
            // mezcla continua de las 3 zonas: sin saltos al cruzar una frontera
            // Prediccion solo hacia el exterior; aporte limitado a 12 mm.
            const float avance = fmaxf(-12.0f / POS_MAX, fminf(12.0f / POS_MAX, (V4_PRED_S + 0.015f * fminf(1.0f, fabsf(g_ctl[MOTOR_IZQ].rpm_f + g_ctl[MOTOR_DER].rpm_f) / 2200.0f)) * d_filt));
            const float ep = fmaxf(-1.0f, fminf(1.0f, e + ((e * avance > 0.0f) ? avance : 0.0f)));
            const float ap = fabsf(ep) * POS_MAX;
            const float t1 = fmaxf(0.0f, fminf(1.0f, (ap - g_seg.lim1) / g_seg.mezcla + 0.5f));
            const float t3 = fmaxf(0.0f, fminf(1.0f, (ap - g_seg.lim3) / g_seg.mezcla + 0.5f));
            const float z[3] = {1.0f - t1, t1 - t3, t3};
            float kp = 0.0f, ki = 0.0f, kd = 0.0f;
            for (int i = 0; i < 3; i++) { kp += z[i] * g_seg.kp[i]; ki += z[i] * g_seg.ki[i]; kd += z[i] * g_seg.kd[i]; }
            zona = (t3 >= 0.5f) ? 3 : (t1 >= 0.5f) ? 2 : 1;
            integ += ki * e * g_ts_s;
            integ = fmaxf(-lim, fminf(lim, integ));
            const float y_neu = neurona_paso(&g_neu, e, d_filt, !neu_sat);   // neurona adaptativa
            // Evitar duplicar por completo el efecto derivativo.
            giro = sg * (kp * (e + 0.35f * (ep - e)) + integ + kd * d_filt + y_neu);
            // V6: indicadores de demanda, no medicion directa de curvatura.
            const float ag = fabsf(giro);
            const float techo = fminf(g_seg.v_set, lim);
            const float piso = fminf(g_seg.v_min, techo);
            const float crucero = fmaxf(piso, techo * (1100.0f / 1300.0f));
            const float cerrada = fmaxf(piso, techo * (750.0f / 1300.0f));
            const bool candidata = fabsf(sd.pos) <= 10.0f && fabsf(d_filt) <= 2.0f && ag <= 100.0f;
            if (!candidata) { rect_candidata = false; rect_estable = false; }
            else {
                if (!rect_candidata) { rect_candidata = true; rect_desde = ahora; }
                rect_estable = (uint32_t)(ahora - rect_desde) >= (g_plan == 4 ? (uint32_t)(g_rect4 * 1000.0f) : V6_RECT_MS);
            }
            const float rp = fmaxf(0.0f, fminf(1.0f, (ap - 24.0f) / 18.0f));
            const float rg = fmaxf(0.0f, fminf(1.0f, (ag - 300.0f) / 350.0f));
            const float riesgo = fmaxf(rp, rg);
            const float perfil = rect_estable ? techo : crucero - (crucero - cerrada) * riesgo;
            vb = fmaxf(piso, fminf(techo, perfil - g_seg.k_curv * ag));
            if (g_plan == 2) {
                vb = techo; // solo seguimiento valido; rampa y desaturacion siguen activas
            } else if (g_plan == 3) {
                // Riesgo por posicion actual y tendencia hacia el borde, no por giro duplicado.
                const float pos = fabsf(sd.pos);
                const bool entrando = e * d_filt > 0.0f;
                const float pred = fminf(POS_MAX, pos + (entrando ? fminf(12.0f, fabsf(d_filt)*POS_MAX*0.035f) : 0.0f));
                const float riesgo_pos = fmaxf(0.0f, fminf(1.0f, (pred - 22.0f)/20.0f));
                const float riesgo_borde = fmaxf(0.0f, fminf(1.0f, (pos - 36.0f)/9.0f));
                const float riesgo_dyn = fmaxf(riesgo_borde, riesgo_pos * (entrando ? 1.0f : 0.65f));
                vb = techo - (techo - piso)*riesgo_dyn;
            }
            if (g_plan == 4) {
                const float pos = fabsf(sd.pos);
                const bool outward = e * d_filt > 0.0f;
                const float delta = fminf(15.0f, fabsf(d_filt)*POS_MAX*g_pred4*0.001f);
                const float pred = fminf(POS_MAX, pos + (outward ? delta : 0.0f));
                const float mid = fmaxf(piso, fminf(techo, g_mid));
                const float edge = fmaxf(0.0f, fminf(1.0f, (pos-32.0f)/10.0f));
                const float risk = fmaxf(edge, fmaxf(0.0f, fminf(1.0f, (pred-20.0f)/20.0f)));
                const float turn = fmaxf(0.0f, fminf(1.0f, (ag-350.0f)/400.0f));
                const float severity = fmaxf(risk, turn);
                const float release = (!outward && pos < 24.0f) ? fmaxf(0.0f, fminf(1.0f, (24.0f-pos)/14.0f)) : 0.0f;
                vb = rect_estable ? techo : mid - (mid-piso)*severity + (techo-mid)*release*(1.0f-severity)*0.5f;
                vb = fmaxf(piso, fminf(techo, vb));
            }
            giro_last = giro;
        } else {
            rect_candidata = false; rect_estable = false;
            if (!perdida) {
                perdida = true; t_perdida = ahora; g_neu.x_val = false;
                vb_perdida = vb_rampa;
                recuperando = false;
            }
            const float t_ms = (float)(uint32_t)(ahora - t_perdida) * 1e-3f;
            if (t_ms < g_seg.t_inercia_ms && t_ms < g_seg.t_busqueda_ms) {
                fase = F_INERCIA;
                giro = giro_last;
                // V4: desaceleracion gradual desde la referencia previa a la perdida.
                // 80% al inicio, 50% al terminar la ventana de inercia.
                const float q = fminf(1.0f, t_ms / fmaxf(1.0f, g_seg.t_inercia_ms));
                vb = vb_perdida * (0.90f - 0.25f * q);
            } else if (t_ms < g_seg.t_busqueda_ms && t_ms < g_seg.t_inercia_ms + V4_ARCO_MS) {
                // Arco corto: no aumentar velocidad si ya se venia despacio.
                fase = F_BUSQUEDA;
                const float lado = e_last < 0.0f ? -1.0f : 1.0f;
                vb = fminf(500.0f, 0.60f * vb_perdida);
                giro = sg * lado * fminf(vb, fmaxf(fabsf(g_seg.v_busq), 0.75f * fabsf(giro_last)));
            } else if (t_ms < g_seg.t_busqueda_ms) {
                fase = F_BUSQUEDA;
                // Búsqueda: primero gira 0.7 s hacia el lado por donde salió la línea; si no la encuentra,
                // barre alternando el sentido cada 1.4 s hasta t_busqueda (reglamento: 15 s para volver).
                float lado = (e_last > 0.0f) ? 1.0f : (e_last < 0.0f) ? -1.0f : 1.0f;
                const float ts = t_ms - g_seg.t_inercia_ms - V4_ARCO_MS;
                if (ts >= 700.0f && (((int)((ts - 700.0f) / 1400.0f)) & 1) == 0) lado = -lado;
                giro = sg * lado * g_seg.v_busq;
                vb = 0.0f;
            } else {
                fase = F_PARADA;
            }
        }

        if (fase == F_PARADA) {                     // frenado activo del puente H y salida
            for (uint8_t m = 0; m < N_MOT; m++) motor_freno(m);
            cprintf("# Seguidor: PARADA de seguridad (%s)\n", viejo ? "regleta sin datos" : "linea perdida");
            imprimir_neu();
            busy_wait_ms(300);
            motores_parar();
            return false;
        }

        // ---- rampa de v_base (sube con pendiente limitada, baja de inmediato) y desaturación
        if (vb > vb_rampa) {
            if (recuperando && (uint32_t)(ahora - t_rec) >= V4_REC_MS) recuperando = false;
            const float acel = (g_plan == 4 && linea && (rect_estable || (e*d_filt <= 0.0f && fabsf(sd.pos)<24.0f))) ? g_acc4 : (linea && rect_estable) ? fmaxf(g_seg.acel, V6_ACEL_RECT) : (linea && recuperando && fabsf(sd.pos) <= g_seg.lim3 && e * d_filt <= 0.0f)
                ? fmaxf(g_seg.acel, V4_ACEL_REC) : g_seg.acel;
            vb_rampa += acel * g_ts_s;
            if (vb_rampa > vb) vb_rampa = vb;
        } else {
            // Limitar bajada solo con linea valida; busqueda y seguridad conservan prioridad.
            vb_rampa = (linea && !(fabsf(sd.pos) >= 30.0f && e * d_filt > 0.0f)) ? fmaxf(vb, vb_rampa - (g_plan == 4 ? g_dec4 : V6_DECEL) * g_ts_s) : vb;
        }
        neu_sat = fabsf(giro) >= 0.98f * lim;
        giro = fmaxf(-lim, fminf(lim, giro));
        float vbc = vb_rampa;
        if (vbc + fabsf(giro) > lim) vbc = lim - fabsf(giro);
        ref[MOTOR_IZQ] = vbc + giro;
        ref[MOTOR_DER] = vbc - giro;

        // ---- lazos internos de velocidad
        float u[N_MOT];
        for (uint8_t m = 0; m < N_MOT; m++) u[m] = ctl_paso(&g_ctl[m], ref[m], d[m], fase == F_SIGUE);
        for (uint8_t m = 0; m < N_MOT; m++) motor_aplicar(m, u[m]);

        v7_stat(&ctl_ti, time_us_32() - ctl_inicio);
        if (n % (1000000u / g_ts_us) == 0u && n != 0u) v7_diag(&adc_t, &edad_t, &ctl_ti, &pub_t);
        {   // registro de la muestra (métricas: saturaciones, pérdidas, velocidad)
            uint8_t fl = 0;
            if (fabsf(u[0]) >= 0.98f * (float)PWM_MAX) fl |= LOG_FLAG_U1;
            if (fabsf(u[1]) >= 0.98f * (float)PWM_MAX) fl |= LOG_FLAG_U2;
            if (fabsf(giro) >= 0.98f * lim)            fl |= LOG_FLAG_GIRO;
            if (vbc < vb_rampa - 0.5f)                 fl |= LOG_FLAG_VB;
            if (neu_sat)                               fl |= LOG_FLAG_NEU;
            if ((n % log_div()) == 0u)
                log_agregar(sd.pos, giro, vbc, vb, fase, zona, viejo ? 3u : (uint8_t)sd.estado, fl, sd.L);
        }
        g_stel.e = e;
        g_stel.giro = giro;
        g_stel.vbase = vbc;
        g_stel.fase = fase;
        g_stel.zona = zona;
        bt_mon_publicar(sd.pos, g_ctl[MOTOR_IZQ].rpm_f, g_ctl[MOTOR_DER].rpm_f, giro, vbc, fase);
        if ((n % (80u * log_div())) == 80u * log_div() - 1u) imprimir_neu();                 // pesos de la neurona cada ~2 s (líneas '#')
        memcpy(g_ntel, g_neu.w, sizeof g_ntel);
        if ((n % log_div()) == 0u) imprimir_muestra(n);       // telemetría a ~25 ms
    }
}

// Lectura de RPM y sentido (ambos motores): adelante 3 s, pausa 1 s, atrás 3 s, pausa 1 s (al 50 %).
// Cada 100 ms imprime  L,t_s,rpm1,rpm2
static bool lectura_sentido(void) {
    static const struct { uint16_t pwm; bool adelante; uint32_t dur_us; } SEG[] = {
        {2048, true, 3000000u}, {0, true, 1000000u}, {2048, false, 3000000u}, {0, true, 1000000u}
    };
    int32_t acum[N_MOT] = {0, 0};
    uint32_t per = 100000u / g_ts_us;
    if (per < 1) per = 1;
    uint32_t m_cnt = 0, total = 0;

    cprintf("# Lectura de RPM y sentido\n");
    tick_iniciar();
    for (size_t s = 0; s < sizeof(SEG) / sizeof(SEG[0]); s++) {
        const uint32_t muestras = SEG[s].dur_us / g_ts_us;
        for (uint32_t j = 0; j < muestras; j++, total++) {
            int32_t d[N_MOT];
            tick_esperar(d);
            for (uint8_t m = 0; m < N_MOT; m++) acum[m] += d[m];
            if (j == 0) for (uint8_t m = 0; m < N_MOT; m++) motor_set(m, SEG[s].pwm, SEG[s].adelante);
            if (rx_pop() == CMD_STOP) {
                motores_parar();
                cprintf("# Abortado\n");
                return false;
            }
            if (++m_cnt >= per) {
                const float k = g_rpm_por_cuenta / (float)per;
                cprintf("L,%.3f,%.1f,%.1f\n", (double)((float)total * g_ts_s),
                       (double)((float)acum[0] * k), (double)((float)acum[1] * k));
                acum[0] = acum[1] = 0;
                m_cnt = 0;
            }
        }
    }
    motores_parar();
    return true;
}


// ============================================================================
//                 REGLETA DE 16 SENSORES (se ejecuta SOLO en el núcleo 0)
// ============================================================================
#define NUM_CAPTURAS_CALIBRACION     10
#define VISUALIZACION_TIEMPO_MS      30000u
#define LECTURA_INTERVALO_MS         50u        // visualizaciones y v8
#define MUX_SETTLE_US                10u       // antes 100 us (main.c usa 5 us)
#define EMITTER_SETTLE_US            300u
#define LIVE_FILTER_SAMPLES          3

#define ADC_MAX_10BIT                1023.0f
#define ALL_WHITE_THRESHOLD_FACTOR   0.20f
#define LINE_DETECT_THRESHOLD        (ADC_MAX_10BIT * ALL_WHITE_THRESHOLD_FACTOR)
#define MIN_CALIBRATION_SPAN         50.0f
#define MIN_VALID_SENSORS_FOR_TRACKING 4
#define POSITION_EPSILON             0.25f

#define EMITTER_ON_LEVEL             1
#define EMITTER_OFF_LEVEL            0

// ---- Conexión de la regleta por el conector J4 (52207-0860) de la placa principal.
// Pines de J4: 1 DG5, 2 DG4, 3 DG3, 4 DG2, 5 DG1, 6 A0, 7 GND, 8 VS (DG1..DG5 = GP11..GP15, A0 = GP26).
// El cable plano es recto, así que invierte la numeración (pin n <-> pin 9-n) y la tarjeta de sensores
// (1 VCC, 2 AGND, 3 ANALOG, 4 LED_ON, 5 C0, 6 C1, 7 C2, 8 C3) queda así:
//   LED_ON = DG1 (GP11) | C0 = DG2 (GP12) | C1 = DG3 (GP13) | C2 = DG4 (GP14) | C3 = DG5 (GP15)
// (VS->VCC, GND->AGND y A0->ANALOG coinciden con esta inversión, lo que la confirma).
#define J2_DG1   11
#define J2_DG2   12
#define J2_DG3   13
#define J2_DG4   14
#define J2_DG5   15
static const uint LED_ON_PIN = J2_DG1;          // control de emisores IR (alto = encendidos)
static const uint ADC_PIN = 26;                 // GP26 = ADC0 (A0 del J2)
static const uint MUX_PINS[4] = {J2_DG2, J2_DG3, J2_DG4, J2_DG5};   // C0..C3
// Canal del multiplexor que corresponde al sensor i (posición -45 mm + i*6 mm). Identidad = como en la protoboard.
static const uint8_t MUX_CANAL[NUM_SENSORES] = {0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15};
static const float SENSOR_STEP = (POS_MAX - POS_MIN) / (NUM_SENSORES - 1);

typedef enum { VIZ_NINGUNA = 0, VIZ_ADC_OFF, VIZ_ADC_ON, VIZ_DIFF, VIZ_Y, VIZ_L } viz_t;
static viz_t    g_viz = VIZ_NINGUNA;
static uint32_t g_viz_t0_ms, g_viz_last_ms;
static bool     g_stream = false;               // v8: imprime DATA,TRACK
static uint32_t g_stream_last_ms;

static uint16_t g_adc_off[NUM_SENSORES];
static uint16_t g_adc_on[NUM_SENSORES];
static float g_x_live[NUM_SENSORES];
static float g_x_white[NUM_SENSORES];
static float g_x_black[NUM_SENSORES];
static float g_y_calibrated[NUM_SENSORES];
static float g_line_strength[NUM_SENSORES];

// Mediana temporal de 3 muestras (solo para Y/L/posición)
static float g_x_history[LIVE_FILTER_SAMPLES][NUM_SENSORES];
static uint8_t g_x_history_index = 0;
static bool g_x_history_ready = false;

static bool g_white_captured = false;
static bool g_black_captured = false;
static bool g_cal_ok = false;                   // calibración completa y con sensores suficientes
static float g_sensor_positions[NUM_SENSORES];

// Memoria de trayectoria para estimar por dónde salió la línea. Dirección: -1 izquierda, +1 derecha.
static bool g_have_previous_line = false;
static float g_previous_line_position = 0.0f;
static int g_last_direction = 0;

static uint32_t g_sd_n = 0;
static uint32_t g_t_pub_us = 0;

static void print_float_2(float value) {
    // 2 decimales sin depender de que printf tenga soporte float
    int32_t scaled = (int32_t)(fabsf(value) * 100.0f + 0.5f);
    if (value < 0.0f && scaled != 0) printf("-");
    printf("%ld.%02ld", (long)(scaled / 100), (long)(scaled % 100));
}

static void print_u16_vector(const char *tag, const uint16_t values[]) {
    printf("DATA,%s", tag);
    for (int i = 0; i < NUM_SENSORES; ++i) printf(",%u", (unsigned)values[i]);
    printf("\n");
}

static void print_float_vector_rounded(const char *tag, const float values[]) {
    printf("DATA,%s", tag);
    for (int i = 0; i < NUM_SENSORES; ++i) {
        int value = (int)(values[i] >= 0.0f ? values[i] + 0.5f : values[i] - 0.5f);
        printf(",%d", value);
    }
    printf("\n");
}

static void imprimir_menu_regleta(void) {
    printf("# REGLETA (comandos 'v<n>' + Enter):\n");
    printf("#  v1 ADC_OFF | v2 ADC_ON | v3 X=OFF-ON | v4 captura BLANCO | v5 captura NEGRO\n");
    printf("#  v6 Y | v7 L=1023-Y | v8 posicion en vivo | v9 detiene v8 | x termina todo | v1-v7 duran 30 s\n");
    printf("#  Calibrar antes de seguir linea: v4 (sobre blanco) y v5 (sobre negro)\n");
}

static bool calibration_is_captured(void) { return g_white_captured && g_black_captured; }
static float calibration_span_for_sensor(int i) { return fabsf(g_x_white[i] - g_x_black[i]); }

// Un sensor sin contraste no invalida la regleta: normalize_sensors() lo trata como blanco (L=0).
static int count_valid_calibration_sensors(void) {
    if (!calibration_is_captured()) return 0;
    int valid_count = 0;
    for (int i = 0; i < NUM_SENSORES; ++i)
        if (calibration_span_for_sensor(i) >= MIN_CALIBRATION_SPAN) ++valid_count;
    return valid_count;
}

static void print_calibration_diagnostics(void) {
    if (!calibration_is_captured()) return;
    int valid_count = count_valid_calibration_sensors();
    printf("CALIBRATION,VALID_SENSORS,%d,%d\n", valid_count, NUM_SENSORES);
    if (valid_count < NUM_SENSORES) {
        printf("WARNING,CALIBRATION_LOW_CONTRAST_SENSORS,");
        bool first = true;
        for (int i = 0; i < NUM_SENSORES; ++i) {
            float span = calibration_span_for_sensor(i);
            if (span < MIN_CALIBRATION_SPAN) {
                if (!first) printf(",");
                printf("%d:%d", i, (int)(span + 0.5f));
                first = false;
            }
        }
        printf("\n");
    }
    if (valid_count < MIN_VALID_SENSORS_FOR_TRACKING)
        printf("WARNING,TRACKING_MAY_BE_UNRELIABLE,%d,%d\n", valid_count, MIN_VALID_SENSORS_FOR_TRACKING);
}

// ---------------------- Multiplexor y ADC ----------------------
static void set_mux_channel(uint channel) {
    for (uint bit = 0; bit < 4; ++bit) gpio_put(MUX_PINS[bit], (channel >> bit) & 0x01u);
}

static uint16_t median3_u16(uint16_t a, uint16_t b, uint16_t c) {
    if (a > b) { uint16_t t = a; a = b; b = t; }
    if (b > c) { uint16_t t = b; b = c; c = t; }
    if (a > b) { uint16_t t = a; a = b; b = t; }
    return b;
}

static uint16_t read_sensor_10bit(uint channel) {
    set_mux_channel(channel);
    sleep_us(MUX_SETTLE_US);
    (void)adc_read();                           // la primera conversión se descarta (cambio del mux)
    uint16_t a = adc_read();
    uint16_t b = adc_read();
    uint16_t c = adc_read();
    return (uint16_t)(median3_u16(a, b, c) >> 2);   // 12 -> 10 bits
}

static void read_all_sensors(bool emitters_on, uint16_t values_10bit[]) {
    gpio_put(LED_ON_PIN, emitters_on ? EMITTER_ON_LEVEL : EMITTER_OFF_LEVEL);
    sleep_us(EMITTER_SETTLE_US);
    for (uint channel = 0; channel < NUM_SENSORES; ++channel)
        values_10bit[channel] = read_sensor_10bit(MUX_CANAL[channel]);
}

static void read_differential(float x_values[]) {
    read_all_sensors(false, g_adc_off);
    read_all_sensors(true, g_adc_on);
    gpio_put(LED_ON_PIN, EMITTER_OFF_LEVEL);
    for (int i = 0; i < NUM_SENSORES; ++i)
        x_values[i] = (float)g_adc_off[i] - (float)g_adc_on[i];   // compensa la luz ambiente
}

static float median3_float(float a, float b, float c) {
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { float t = b; b = c; c = t; }
    if (a > b) { float t = a; a = b; b = t; }
    return b;
}

static void read_filtered_differential(float filtered_x[]) {
    float current[NUM_SENSORES];
    read_differential(current);
    if (!g_x_history_ready) {
        for (int k = 0; k < LIVE_FILTER_SAMPLES; ++k)
            for (int i = 0; i < NUM_SENSORES; ++i) g_x_history[k][i] = current[i];
        g_x_history_index = 0;
        g_x_history_ready = true;
    } else {
        g_x_history_index = (uint8_t)((g_x_history_index + 1u) % LIVE_FILTER_SAMPLES);
        for (int i = 0; i < NUM_SENSORES; ++i) g_x_history[g_x_history_index][i] = current[i];
    }
    for (int i = 0; i < NUM_SENSORES; ++i)
        filtered_x[i] = median3_float(g_x_history[0][i], g_x_history[1][i], g_x_history[2][i]);
}

// --------------------- Calibración y escala ---------------------
static void capture_surface(bool white_surface) {
    float sums[NUM_SENSORES] = {0.0f};
    float sample[NUM_SENSORES];
    printf("CAPTURANDO %s: %d pares OFF/ON...\n", white_surface ? "BLANCO" : "NEGRO", NUM_CAPTURAS_CALIBRACION);
    fflush(stdout);
    for (int capture = 0; capture < NUM_CAPTURAS_CALIBRACION; ++capture) {
        read_differential(sample);
        for (int i = 0; i < NUM_SENSORES; ++i) sums[i] += sample[i];
        sleep_ms(10);
    }
    for (int i = 0; i < NUM_SENSORES; ++i) {
        float average = sums[i] / (float)NUM_CAPTURAS_CALIBRACION;
        if (white_surface) g_x_white[i] = average; else g_x_black[i] = average;
    }
    if (white_surface) { g_white_captured = true; printf("CAPTURE,WHITE,OK\n"); }
    else               { g_black_captured = true; printf("CAPTURE,BLACK,OK\n"); }
    print_float_vector_rounded(white_surface ? "X_WHITE" : "X_BLACK", white_surface ? g_x_white : g_x_black);
    g_cal_ok = calibration_is_captured() && (count_valid_calibration_sensors() >= MIN_VALID_SENSORS_FOR_TRACKING);
    print_calibration_diagnostics();
    g_x_history_ready = false;
    fflush(stdout);
}

static void normalize_sensors(const float x_values[], float y_values[], float line_values[]) {
    for (int i = 0; i < NUM_SENSORES; ++i) {
        float denominator = g_x_white[i] - g_x_black[i];
        float y;
        if (fabsf(denominator) < MIN_CALIBRATION_SPAN) {
            y = ADC_MAX_10BIT;                  // sin contraste: se trata como "no detecta línea"
        } else {
            y = ADC_MAX_10BIT * (x_values[i] - g_x_black[i]) / denominator;
        }
        if (y < 0.0f) y = 0.0f;
        if (y > ADC_MAX_10BIT) y = ADC_MAX_10BIT;
        y_values[i] = y;
        line_values[i] = ADC_MAX_10BIT - y;     // blanco ~ 0, negro ~ 1023
    }
}

// Centroide local: solo el grupo contiguo al pico fisico.
#define CENTROIDE_PISO_REL 0.10f
static float centroide_local(const float L[], int pico, float maximo) {
    const float piso = CENTROIDE_PISO_REL * maximo;
    int iz = pico, id = pico;
    while (iz > 0 && L[iz-1] > piso) --iz;
    while (id < NUM_SENSORES-1 && L[id+1] > piso) ++id;
    float suma = 0.0f, momento = 0.0f;
    for (int i = iz; i <= id; ++i) {
        const float w = L[i] - piso;
        suma += w;
        momento += w * (POS_MIN + i * SENSOR_STEP);
    }
    return suma > 0.0f ? momento / suma : POS_MIN + pico * SENSOR_STEP;
}

static float estimate_lost_line_position(void) {
    if (!g_have_previous_line) return 0.0f;
    if (g_previous_line_position <= POS_MIN + 1.5f * SENSOR_STEP) return POS_MIN;
    if (g_previous_line_position >= POS_MAX - 1.5f * SENSOR_STEP) return POS_MAX;
    if (g_last_direction < 0) return POS_MIN;
    if (g_last_direction > 0) return POS_MAX;
    return g_previous_line_position;
}

// Devuelve la posición [mm] y pone *ok = true si hay línea detectada
static float calculate_line_position_centroid(const float line_values[], bool *ok) {
    float maximum = 0.0f;
    int max_index = 0;
    for (int i = 0; i < NUM_SENSORES; ++i) {
        if (line_values[i] > maximum) { maximum = line_values[i]; max_index = i; }
    }
    if (maximum < LINE_DETECT_THRESHOLD) {
        *ok = false;
        return estimate_lost_line_position();
    }
    float position = centroide_local(line_values, max_index, maximum);
    if (position < POS_MIN) position = POS_MIN;
    if (position > POS_MAX) position = POS_MAX;
    if (g_have_previous_line) {
        float difference = position - g_previous_line_position;
        if (difference > POSITION_EPSILON) g_last_direction = 1;
        else if (difference < -POSITION_EPSILON) g_last_direction = -1;
    }
    g_previous_line_position = position;
    g_have_previous_line = true;
    *ok = true;
    return position;
}

// ------------------ Tarea de la regleta (bucle del núcleo 0) -----------------
static void regleta_tarea(void) {
    const uint32_t now_ms = to_ms_since_boot(get_absolute_time());

    if (g_viz != VIZ_NINGUNA) {                 // visualizaciones de diagnóstico (30 s); no publican posición
        if ((uint32_t)(now_ms - g_viz_t0_ms) >= VISUALIZACION_TIEMPO_MS) {
            printf("END,VISUALIZATION\n");
            fflush(stdout);
            g_viz = VIZ_NINGUNA;
            g_x_history_ready = false;
            return;
        }
        if ((uint32_t)(now_ms - g_viz_last_ms) < LECTURA_INTERVALO_MS) return;
        g_viz_last_ms = now_ms;
        switch (g_viz) {
            case VIZ_ADC_OFF: read_all_sensors(false, g_adc_off); print_u16_vector("ADC_OFF", g_adc_off); break;
            case VIZ_ADC_ON:
                read_all_sensors(true, g_adc_on);
                gpio_put(LED_ON_PIN, EMITTER_OFF_LEVEL);
                print_u16_vector("ADC_ON", g_adc_on);
                break;
            case VIZ_DIFF: read_differential(g_x_live); print_float_vector_rounded("X", g_x_live); break;
            case VIZ_Y:
                read_filtered_differential(g_x_live);
                normalize_sensors(g_x_live, g_y_calibrated, g_line_strength);
                print_float_vector_rounded("Y", g_y_calibrated);
                break;
            case VIZ_L:
                read_filtered_differential(g_x_live);
                normalize_sensors(g_x_live, g_y_calibrated, g_line_strength);
                print_float_vector_rounded("L", g_line_strength);
                break;
            default: break;
        }
        fflush(stdout);
        return;
    }

    // ---- seguimiento en segundo plano: lee, calcula y publica cada SENS_PERIODO_US
    const uint32_t now_us = time_us_32();
    if ((uint32_t)(now_us - g_t_pub_us) < SENS_PERIODO_US) return;
    g_t_pub_us = now_us;

    sens_dato_t d;
    memset(&d, 0, sizeof d);
    if (!g_cal_ok) {
        d.estado = SENS_SIN_CAL;
        d.pos = 0.0f;
    } else {
        read_differential(g_x_live);            // sin mediana de 3 muestras: menos retardo
        normalize_sensors(g_x_live, g_y_calibrated, g_line_strength);
        bool ok = false;
        d.pos = calculate_line_position_centroid(g_line_strength, &ok);
        d.estado = ok ? SENS_OK : SENS_PERDIDA;
        for (int i = 0; i < NUM_SENSORES; ++i) d.L[i] = (uint16_t)(g_line_strength[i] + 0.5f);
    }
    d.t_us = time_us_32();
    d.adquisicion_us = d.t_us - now_us;
    d.n = ++g_sd_n;
    sens_publicar(&d);

    if (g_stream && stdio_usb_connected() && (uint32_t)(now_ms - g_stream_last_ms) >= LECTURA_INTERVALO_MS) {
        g_stream_last_ms = now_ms;
        printf("DATA,TRACK,");
        print_float_2(d.pos);
        printf(",%s", d.estado == SENS_OK ? "LINE_OK" : d.estado == SENS_PERDIDA ? "LINE_LOST" : "NO_CAL");
        for (int i = 0; i < NUM_SENSORES; ++i) printf(",%u", (unsigned)d.L[i]);
        printf("\n");
        fflush(stdout);
    }
}

static void viz_iniciar(viz_t v, const char *etiqueta) {
    g_viz = v;
    g_viz_t0_ms = to_ms_since_boot(get_absolute_time());
    g_viz_last_ms = 0;
    g_x_history_ready = false;
    printf("BEGIN,%s,%u_ms\n", etiqueta, (unsigned)VISUALIZACION_TIEMPO_MS);
    fflush(stdout);
}

static void regleta_detener(void) {             // 'x'
    if (g_viz != VIZ_NINGUNA) { if (stdio_usb_connected()) printf("END,VISUALIZATION\n"); g_viz = VIZ_NINGUNA; }
    if (g_stream) { if (stdio_usb_connected()) printf("END,TRACK\n"); g_stream = false; }
    g_x_history_ready = false;
    if (stdio_usb_connected()) fflush(stdout);
}

// s = texto tras la 'v' (p. ej. "4")
static void regleta_comando(const char *s) {
    const char c = s[0];
    if (g_modo == MODO_SEGUIR && c != '8' && c != '9' && c != '0') {
        printf("# ERROR: el seguidor esta activo; detengalo con x antes de usar v%c\n", c);
        return;
    }
    switch (c) {
        case '0': imprimir_menu_regleta(); break;
        case '1': viz_iniciar(VIZ_ADC_OFF, "ADC_OFF"); break;
        case '2': viz_iniciar(VIZ_ADC_ON, "ADC_ON"); break;
        case '3': viz_iniciar(VIZ_DIFF, "X_DIFFERENTIAL"); break;
        case '4': capture_surface(true); break;
        case '5': capture_surface(false); break;
        case '6':
        case '7':
            if (!calibration_is_captured()) {
                printf("ERROR,CALIBRATION_NOT_CAPTURED,Realice v4 (blanco) y v5 (negro).\n");
                break;
            }
            if (c == '6') viz_iniciar(VIZ_Y, "Y_NORMALIZED"); else viz_iniciar(VIZ_L, "L_LINE_STRENGTH");
            break;
        case '8':
            if (!g_cal_ok) {
                printf("ERROR,CALIBRATION_NOT_VALID,Realice v4 (blanco) y v5 (negro) con >= %d sensores con contraste.\n",
                       MIN_VALID_SENSORS_FOR_TRACKING);
                print_calibration_diagnostics();
                break;
            }
            g_viz = VIZ_NINGUNA;
            g_have_previous_line = false;
            g_last_direction = 0;
            g_stream = true;
            printf("BEGIN,TRACK,x_para_salir\n");
            break;
        case '9':
            if (g_stream) { g_stream = false; printf("END,TRACK\n"); }
            break;
        default: printf("# Comando v%c no valido (v0 = menu)\n", c); break;
    }
    fflush(stdout);
}

static void regleta_hw_init(void) {
    gpio_init(LED_ON_PIN);
    gpio_set_dir(LED_ON_PIN, GPIO_OUT);
    gpio_put(LED_ON_PIN, EMITTER_OFF_LEVEL);
    for (int i = 0; i < 4; ++i) {
        gpio_init(MUX_PINS[i]);
        gpio_set_dir(MUX_PINS[i], GPIO_OUT);
        gpio_put(MUX_PINS[i], 0);
    }
    adc_init();
    adc_gpio_init(ADC_PIN);
    adc_select_input(0);                        // GP26 = ADC0
    for (int i = 0; i < NUM_SENSORES; ++i) {
        g_sensor_positions[i] = POS_MIN + (float)i * SENSOR_STEP;
        g_y_calibrated[i] = ADC_MAX_10BIT;
    }
}


// ============================ INICIALIZACIÓN ===========================
static void hw_init_motores(void) {
    config_recalcular();

    // nSLEEP en alto = puente activo
    for (uint8_t m = 0; m < N_MOT; m++) {
        gpio_init(SLP_PIN[m]); gpio_set_dir(SLP_PIN[m], GPIO_OUT); gpio_put(SLP_PIN[m], 1);
    }

    // PWM de 12 bits (~30.5 kHz) en las dos entradas de cada puente (A y B). Slices: GP2 -> 1, GP10 y GP27 -> 5, GP6 -> 3
    // (GP10 y GP27 comparten slice: mismo periodo, niveles independientes).
    for (uint8_t m = 0; m < N_MOT; m++) {
        const uint8_t pines[2] = {PH_PIN[m], PWM_PIN[m]};
        for (int i = 0; i < 2; i++) {
            pwm_set_gpio_level(pines[i], PWM_FULL);                // arranca en alto (freno) antes de enrutar el pin
            gpio_set_function(pines[i], GPIO_FUNC_PWM);
            const uint slice = pwm_gpio_to_slice_num(pines[i]);
            pwm_set_wrap(slice, PWM_MAX);
            pwm_set_clkdiv(slice, 1.0f);
            pwm_set_enabled(slice, true);
        }
    }
    motores_parar();
    // Los encoders se inician en core1_main (la IRQ de GPIO queda en el núcleo que la habilita)
}

// ====================== DIAGNÓSTICO DE ENCODERS Y PUENTES (comando 'd') ======================
// Fase 1 (10 s): lee A/B y cuentas con el motor APAGADO. Gira cada rueda a mano UNA vuelta: las cuentas deben
//   subir ~cuentas_rev (con signo según el sentido) y con la rueda quieta no deben cambiar ni acumular "mal".
// Fase 2: tabla de verdad estática de PH/EN. Fase 3: barrido de PWM con PH fijo. Todo sin controlador.
static bool diag_espera(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
        if (rx_pop() == CMD_STOP) { motores_parar(); cprintf("# Abortado\n"); return false; }
        busy_wait_us(1000);
    }
    return true;
}
static void diag_restaurar_pwm(uint8_t m) {
    pwm_set_gpio_level(PH_PIN[m], PWM_FULL);
    pwm_set_gpio_level(PWM_PIN[m], PWM_FULL);
    gpio_set_function(PH_PIN[m], GPIO_FUNC_PWM);
    gpio_set_function(PWM_PIN[m], GPIO_FUNC_PWM);
}
static bool modo_diag(void) {
    imprimir_config();
    cprintf("# DIAG 1/2: motores apagados. Gira cada rueda a mano; una vuelta = %.0f cuentas x4\n", (double)g_cuentas_rev);
    for (int i = 0; i < 40; i++) {
        const uint32_t all = gpio_get_all();
        cprintf("# D1 M1 A=%u B=%u cuentas=%ld mal=%lu filt=%lu | M2 A=%u B=%u cuentas=%ld mal=%lu filt=%lu\n",
                (unsigned)((all >> ENC_A[0]) & 1u), (unsigned)((all >> ENC_B[0]) & 1u),
                (long)g_enc[0].cnt, (unsigned long)g_enc[0].nmal, (unsigned long)g_enc[0].nfilt,
                (unsigned)((all >> ENC_A[1]) & 1u), (unsigned)((all >> ENC_B[1]) & 1u),
                (long)g_enc[1].cnt, (unsigned long)g_enc[1].nmal, (unsigned long)g_enc[1].nfilt);
        if (!diag_espera(250)) return false;
    }
    // Fase 2: tabla de verdad ESTÁTICA de los pines del driver (EN como salida digital, sin PWM)
    cprintf("# DIAG 2/3: tabla de verdad estatica PH/EN (cada combinacion 1.2 s; las ruedas giran, robot levantado)\n");
    for (uint8_t m = 0; m < N_MOT; m++) {
        gpio_set_function(PWM_PIN[m], GPIO_FUNC_SIO); gpio_set_dir(PWM_PIN[m], GPIO_OUT);
        gpio_set_function(PH_PIN[m], GPIO_FUNC_SIO);  gpio_set_dir(PH_PIN[m], GPIO_OUT);
        static const uint8_t COMB[4][2] = {{0, 0}, {1, 0}, {0, 1}, {1, 1}};     // {A (PH), B (EN)}
        for (int c = 0; c < 4; c++) {
            gpio_put(PH_PIN[m], COMB[c][0]);
            gpio_put(PWM_PIN[m], COMB[c][1]);
            if (!diag_espera(700)) { diag_restaurar_pwm(m); return false; }
            const int32_t c0 = g_enc[m].cnt;
            if (!diag_espera(500)) { diag_restaurar_pwm(m); return false; }
            const int32_t dc = g_enc[m].cnt - c0;
            gpio_put(PWM_PIN[m], 1); gpio_put(PH_PIN[m], 1);           // freno entre combinaciones
            cprintf("# T M%u PH=%u EN=%u -> %ld cuentas en 0.5 s (%.0f RPM)\n", (unsigned)(m + 1),
                    (unsigned)COMB[c][0], (unsigned)COMB[c][1], (long)dc,
                    (double)((float)dc / 0.5f * 60.0f / g_cuentas_rev));
            if (!diag_espera(500)) { diag_restaurar_pwm(m); return false; }
        }
        diag_restaurar_pwm(m);
    }
    // Fase 3: barrido de PWM con el manejo definitivo (motor_set): debe ser LINEAL y simétrico en los dos sentidos
    cprintf("# DIAG 3/3: barrido de PWM (lazo abierto) con el driver definitivo; esperado ~ +-0.715 RPM por cuenta de PWM\n");
    static const uint8_t DUTY[] = {10, 25, 50, 75, 100};
    for (uint8_t m = 0; m < N_MOT; m++) {
        for (int sentido = 0; sentido < 2; sentido++) {
            const bool adelante = (sentido == 0);
            for (size_t k = 0; k < sizeof DUTY; k++) {
                motor_set(m, (uint16_t)((uint32_t)PWM_MAX * DUTY[k] / 100u), adelante);
                if (!diag_espera(700)) return false;
                const int32_t c0 = g_enc[m].cnt;
                if (!diag_espera(400)) return false;
                const int32_t dc = g_enc[m].cnt - c0;
                motor_parar(m);
                cprintf("# S M%u %s duty=%u%% -> %.0f RPM\n", (unsigned)(m + 1), adelante ? "adelante" : "atras",
                        (unsigned)DUTY[k], (double)((float)dc / 0.4f * 60.0f / g_cuentas_rev));
                if (!diag_espera(500)) return false;
            }
        }
    }
    motores_parar();
    return true;
}

// ============================== NÚCLEO 1: CONTROL ==============================
// 8 kB (la pila por defecto del núcleo 1 es de 2 kB y printf con floats no cabe holgada).
// DEBE estar alineada a 8 bytes: el ABI de ARM pasa los double de printf en la pila a direcciones múltiplo de 8;
// con la pila desalineada (4 mod 8) vsnprintf lee los argumentos corridos y imprime basura (p. ej. 2.68e+154).
static uint32_t core1_stack[2048] __attribute__((aligned(8)));

static void core1_main(void) {
    cmd_t cm = {{0}, 0};
    float ref_ign[N_MOT] = {0.0f, 0.0f};
    encoders_iniciar();
    for (uint8_t m = 0; m < N_MOT; m++) ctl_iniciar(&g_ctl[m], m);     // para aceptar comandos en reposo

    for (;;) {
        if (bot_stop_seq != bot_stop_ack) {
            bot_stop_ack = bot_stop_seq;
            bot_inicio_ack = bot_inicio_seq;
            cm.len = 0;
            motores_parar();
        }
        if (bot_inicio_seq != bot_inicio_ack) {
            bot_inicio_ack = bot_inicio_seq;
            cm.len = 0;
            g_modo = MODO_SEGUIR;
            modo_seguidor();
            log_guardar();
            g_modo = MODO_REPOSO;
            cprintf("# Listo\n");
        }
        int ch;
        while ((ch = rx_pop()) != PICO_ERROR_TIMEOUT) {
            if (ch == CMD_STOP) { cm.len = 0; continue; }
            if (cm.len == 0 && (ch == CMD_LECTURA || ch == CMD_CONTROL || ch == CMD_MANUAL || ch == CMD_SEGUIR || ch == CMD_DIAG)) {
                memset(&g_stel, 0, sizeof g_stel);
                if (ch == CMD_LECTURA)      { g_modo = MODO_LECTURA; lectura_sentido(); }
                else if (ch == CMD_CONTROL) { g_modo = MODO_PERFIL;  ciclo_control(); }
                else if (ch == CMD_MANUAL)  { g_modo = MODO_MANUAL;  modo_manual(); }
                else if (ch == CMD_DIAG)    { g_modo = MODO_LECTURA; modo_diag(); }
                else                        { g_modo = MODO_SEGUIR;  modo_seguidor(); log_guardar(); }
                g_modo = MODO_REPOSO;
                cprintf("# Listo\n");
                cm.len = 0;
            } else if (ch == '\n' || ch == '\r') {
                atender_comando(ref_ign, cm.buf, cm.len, true);
                cm.len = 0;
            } else if (cm.len < sizeof(cm.buf) - 1) {
                cm.buf[cm.len++] = (char)ch;
            }
        }
        busy_wait_us(2000);
    }
}

// ============================== NÚCLEO 0: USB + REGLETA ==============================
// Reparte lo que llega por USB: las líneas que empiezan por 'v' son de la regleta (se atienden aquí);
// todo lo demás pasa tal cual al núcleo 1. 'x' va siempre a ambos.
static void rx_caracter(int ch) {
    static bool inicio = true, en_v = false;
    static char vb[24];
    static uint8_t vn = 0;

    if (ch == CMD_STOP) {
        rx_push((char)ch);
        regleta_detener();
        inicio = true; en_v = false; vn = 0;
        return;
    }
    if (en_v) {
        if (ch == '\n' || ch == '\r') {
            vb[vn] = '\0';
            if (vn > 0) regleta_comando(vb);
            en_v = false; vn = 0; inicio = true;
        } else if (vn < sizeof vb - 1) {
            vb[vn++] = (char)ch;
        }
        return;
    }
    if (inicio && ch == 'v') { en_v = true; vn = 0; inicio = false; return; }

    rx_push((char)ch);
    if (ch == '\n' || ch == '\r') inicio = true;
    else if (inicio && (ch == CMD_LECTURA || ch == CMD_CONTROL || ch == CMD_MANUAL || ch == CMD_SEGUIR || ch == CMD_DIAG)) { /* modo de 1 carácter */ }
    else inicio = false;
}

// ============================ BOTONES, LEDs Y ARRANQUE AUTÓNOMO ============================
// Calibración: automática al encender (ver calibracion_inicial). BOT2 ya no se usa.
// BOT1: inicio con cuenta atrás de 5 s (LED1 parpadea); pulsado de nuevo (en cuenta atrás o en marcha) detiene.
// LED1: blanco; LED1+LED2: traslado; LED2: negro/error; LED3: listo.
#define ESPERA_INICIO_MS 5000u
static void leds_init(void) {
    const uint pins[3] = {PIN_LED1, PIN_LED2, PIN_LED3};
    for (int i = 0; i < 3; i++) { gpio_init(pins[i]); gpio_set_dir(pins[i], GPIO_OUT); gpio_put(pins[i], 0); }
    gpio_init(PIN_BOT1); gpio_set_dir(PIN_BOT1, GPIO_IN); gpio_pull_up(PIN_BOT1);
    gpio_init(PIN_BOT2); gpio_set_dir(PIN_BOT2, GPIO_IN); gpio_pull_up(PIN_BOT2);
}
static bool boton_pulsado(uint pin, bool *prev, uint32_t *t_prev) {   // flanco de bajada con antirrebote de 40 ms
    const bool nivel = gpio_get(pin);
    const uint32_t ahora = to_ms_since_boot(get_absolute_time());
    bool evento = false;
    if (*prev && !nivel && (uint32_t)(ahora - *t_prev) > 40u) { evento = true; *t_prev = ahora; }
    *prev = nivel;
    return evento;
}
// V6.3: blanco 3 s, traslado 2 s, negro 3 s. Sin barrido.
// Media recortada por extremos (una muestra minima y maxima por canal).
#define CAL_CAPTURA_US 3000000ll
#define CAL_PAUSA_US 2000000ll
#define CAL_DESCARTE_US 200000ll
static bool cal_estatica(float out[], float ruido[], uint pin) {
    float suma[NUM_SENSORES] = {0}, suma2[NUM_SENSORES] = {0};
    float minimo[NUM_SENSORES], maximo[NUM_SENSORES], x[NUM_SENSORES];
    unsigned n = 0;
    for (int i=0; i<NUM_SENSORES; ++i) { minimo[i]=1e9f; maximo[i]=-1e9f; }
    absolute_time_t inicio = get_absolute_time();
    while (absolute_time_diff_us(inicio, get_absolute_time()) < CAL_CAPTURA_US) {
        gpio_put(pin, 1);
        read_differential(x);
        if (absolute_time_diff_us(inicio, get_absolute_time()) >= CAL_DESCARTE_US) {
            ++n;
            for (int i=0; i<NUM_SENSORES; ++i) {
                suma[i]+=x[i]; suma2[i]+=x[i]*x[i];
                minimo[i]=fminf(minimo[i],x[i]); maximo[i]=fmaxf(maximo[i],x[i]);
            }
        }
        bt_pump(); sleep_ms(5);
    }
    gpio_put(pin, 0);
    if (n < 10) return false;
    for (int i=0; i<NUM_SENSORES; ++i) {
        out[i]=(suma[i]-minimo[i]-maximo[i])/(float)(n-2);
        float media=suma[i]/(float)n;
        ruido[i]=sqrtf(fmaxf(0.0f,suma2[i]/(float)n-media*media));
    }
    return true;
}
static void calibracion_inicial(void) {
    float rb[NUM_SENSORES]={0}, rn[NUM_SENSORES]={0};
    g_cal_ok=false; g_white_captured=false; g_black_captured=false;
    g_x_history_ready=false;
    gpio_put(PIN_LED1,0); gpio_put(PIN_LED2,0); gpio_put(PIN_LED3,0);
    bt_texto("# CAL: BLANCO 3s, robot inmovil\n");
    g_white_captured=cal_estatica(g_x_white,rb,PIN_LED1);
    bt_texto("# CAL: PAUSA 2s, mover a negro\n");
    absolute_time_t inicio=get_absolute_time();
    while (absolute_time_diff_us(inicio,get_absolute_time()) < CAL_PAUSA_US) {
        bool fase=(absolute_time_diff_us(inicio,get_absolute_time())/125000ll)%2==0;
        gpio_put(PIN_LED1,fase); gpio_put(PIN_LED2,fase);
        bt_pump(); sleep_ms(5);
    }
    gpio_put(PIN_LED1,0); gpio_put(PIN_LED2,0);
    bt_texto("# CAL: NEGRO 3s, robot inmovil\n");
    g_black_captured=cal_estatica(g_x_black,rn,PIN_LED2);
    // Exigir contraste correcto en los 16 canales, incluidos los extremos.
    int validos=0;
    for (int i=0; i<NUM_SENSORES; ++i)
        if (g_x_white[i]-g_x_black[i]>=MIN_CALIBRATION_SPAN) ++validos;
    g_cal_ok=calibration_is_captured() && validos==NUM_SENSORES;
    if (stdio_usb_connected()) {
        print_float_vector_rounded("X_WHITE",g_x_white);
        print_float_vector_rounded("X_BLACK",g_x_black);
        print_float_vector_rounded("CAL_STD_WHITE",rb);
        print_float_vector_rounded("CAL_STD_BLACK",rn);
        print_calibration_diagnostics();
        printf("# CAL V6.3: contraste positivo %d/%d\n",validos,NUM_SENSORES);
        fflush(stdout);
    }
    gpio_put(PIN_LED3,g_cal_ok);
    gpio_put(PIN_LED2,!g_cal_ok);
    bt_texto(g_cal_ok ? "# CAL OK: BOT1 para iniciar\n" : "# CAL ERROR: volver a blanco y pulsar BOT1\n");
}

static void bt_monitor_tarea(void) {
    static uint32_t t_ult = 0;
    const uint32_t ahora = to_ms_since_boot(get_absolute_time());
    if (!bt_ok || g_modo != MODO_SEGUIR || (uint32_t)(ahora - t_ult) < 200u) return;
    t_ult = ahora;
    uint32_t s0, s1;
    bt_mon_t c;
    // El monitor nunca debe detener la publicacion de la regleta.
    bool coherente = false;
    for (unsigned intento = 0; intento < 3; ++intento) {
        s0 = g_btm.seq; __dmb(); c = g_btm; __dmb(); s1 = g_btm.seq;
        if (s0 == s1 && !(s0 & 1u)) { coherente = true; break; }
    }
    if (!coherente) return;
    char b[96];
    const int n = snprintf(b, sizeof b, "M,%lu,%.1f,%.0f,%.0f,%.0f,%.0f,%u\n", (unsigned long)ahora,
                           (double)c.pos, (double)c.vl, (double)c.vr, (double)c.giro, (double)c.vbase, (unsigned)c.fase);
    if (n > 0) bt_linea_enviar(b, (uint32_t)n);
}
static void botones_tarea(void) {
    static bool p1 = true;
    static uint32_t tb1 = 0, t_cuenta = 0, t_aviso = 0;
    static bool cuenta = false;
    const uint32_t ahora = to_ms_since_boot(get_absolute_time());

    if (boton_pulsado(PIN_BOT1, &p1, &tb1)) {
        if (cuenta || g_modo == MODO_SEGUIR || bot_inicio_seq != bot_inicio_ack) {
            cuenta = false;
            bot_stop_seq++; __dmb();                    // parada fisica fuera de la cola
            regleta_detener();
            gpio_put(PIN_LED1, 0);
        } else if (g_modo == MODO_REPOSO) {
            if (!g_cal_ok) { calibracion_inicial(); }            // calibración fallida: BOT1 la repite
            else { gpio_put(PIN_LED2, 0); cuenta = true; t_cuenta = ahora; }
        }
    }
    if (cuenta) {
        const uint32_t t = ahora - t_cuenta;
        gpio_put(PIN_LED1, (t / 250u) & 1u);            // parpadeo durante la cuenta atrás
        if (t >= ESPERA_INICIO_MS) {
            cuenta = false;
            gpio_put(PIN_LED1, 1);
            __dmb(); bot_inicio_seq++;                  // arranque fisico fuera de la cola
        }
    } else if (g_modo == MODO_SEGUIR) {
        gpio_put(PIN_LED1, 1);
    } else if (!cuenta) {
        gpio_put(PIN_LED1, 0);
        gpio_put(PIN_LED2, !g_cal_ok);
        gpio_put(PIN_LED3, g_cal_ok);
    }
    if (t_aviso && (uint32_t)(ahora - t_aviso) > 1500u && g_modo != MODO_SEGUIR) { t_aviso = 0; gpio_put(PIN_LED3, 0); }
}

int main(void) {
    gpio_init(PIN_LATCH); gpio_set_dir(PIN_LATCH, GPIO_OUT); gpio_put(PIN_LATCH, LATCH_ACTIVO);   // por defecto: SW1 apaga la placa
    stdio_init_all();
    leds_init();
    bt_iniciar();
    hw_init_motores();
    regleta_hw_init();
    mc_fabrica();
    log_cargar();
    flash_cargar();                                  // si no hay datos válidos quedan los de fábrica

    sleep_ms(200);                                   // sin esperar al USB: debe arrancar solo con el botón
    calibracion_inicial();                           // calibración estática 3+2+3 s antes de lanzar el núcleo 1
    if (stdio_usb_connected()) {
        printf("SEGUIDOR V7.1 DUAL-CORE | nucleo 0: regleta + USB | nucleo 1: control\n");
        printf("Comandos: l lectura | p perfil | m manual | s seguir linea | x detener | v0 menu regleta | G? parametros seguidor\n");
        imprimir_cfg();
    }

    multicore_launch_core1_with_stack(core1_main, core1_stack, sizeof core1_stack);
    flash_safe_execute_core_init();                  // permite que el núcleo 1 escriba la flash

    for (;;) {
        tx_vaciar();
        int ch;
        // No consultar stdio USB si no hay terminal conectado.
        if (stdio_usb_connected()) {
            for (unsigned i = 0; i < 64 && (ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT; ++i)
                rx_caracter(ch);
        }
        for (unsigned i = 0; i < 64 && uart_is_readable(BT_UART); ++i) rx_caracter((int)uart_getc(BT_UART));
        bt_monitor_tarea();
        bt_pump();
        regleta_tarea();
        botones_tarea();
    }
}