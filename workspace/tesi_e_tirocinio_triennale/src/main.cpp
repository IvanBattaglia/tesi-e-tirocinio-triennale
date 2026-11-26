// alimentazione scheda di potenza: 12V ; limite assorbimento di corrente: 1A
// v[m/s] = omega[rad/s] * R_ruota[m]
// velocità bassa = 1.0 rad/s = 0.0485 m/s ; velocità media = 3.0 rad/s = 0.1455 m/s ; velocità massima impostata = 5.5 rad/s = 0.26675 m/s
#include <Arduino.h>
#include <Wire.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <geometry_msgs/msg/point.h>
#include <std_msgs/msg/bool.h>
#include <Adafruit_MotorShield.h>
#include <rmw_microros/rmw_microros.h>
#include <PID_v1.h>

#include "encoder_qei.h"

// =========================================================================
// 1. PARAMETRI FISICI DEL ROBOT (INSERISCI I VALORI REALI DEL TUO ROBOT!)
// =========================================================================
const float TICKS_PER_REV   = 86000.0f; // Tick per 1 giro completo ruota (in quadratura 4x) = 500 CPR * 4 (QEI) * 43 (riduttore) = 86.000
const float WHEEL_RADIUS_M  = 0.0485f; // Raggio ruota in metri
const float WHEEL_BASE_M    = 0.40f;  // Distanza tra i centri delle due ruote in metri
const float MAX_WHEEL_RAD_S = 5.5f; // Limite fisico di sicurezza per la singola ruota in rad/s
const float TICKS_TO_RAD = (2.0f * PI) / TICKS_PER_REV; // Fattore di conversione precalcolato: (2 * PI) / TICKS_PER_REV

// =========================================================================
// 2. PARAMETRI DEL CONTROLLORE PID (IN UNITÀ RAD/S -> PWM)
// =========================================================================
const float PID_SAMPLE_TIME_MS = 20.0f; // 50 Hz
// Guadagni PID tarati per ingresso in rad/s e uscita PWM (-255..255) e calcolati sul guadagno statico K ≈ 0.0255 dei Faulhaber a 12V
double Kp = 40.0, Ki = 200.0, Kd = 0; //grafico 10

// Variabili PID (devono essere tutte double per la libreria PID_v1)
double setpoint1 = 0, input1 = 0, output1 = 0; // Motore 1 (Sinistro / Enc 0)
double setpoint2 = 0, input2 = 0, output2 = 0; // Motore 2 (Destro / Enc 1)

PID pid1(&input1, &output1, &setpoint1, Kp, Ki, Kd, DIRECT);
PID pid2(&input2, &output2, &setpoint2, Kp, Ki, Kd, DIRECT);

// Variabili per il calcolo della velocità dagli encoder
int32_t prev_ticks0 = 0;
int32_t prev_ticks1 = 0;
unsigned long prev_vel_time = 0;

// --- Oggetti ROS2 ---
rcl_subscription_t subscriber;
geometry_msgs__msg__Twist msg_sub;
rcl_subscription_t arm_subscriber;
std_msgs__msg__Bool msg_arm;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

// Publisher 1: Tick cumulativi encoder (x = enc0/sx, y = enc1/dx)
rcl_publisher_t enc_publisher;
geometry_msgs__msg__Point enc_msg;

// Publisher 2: Dati completi PID + velocità ruote (6 valori su Twist)
// linear.x = target SX, linear.y = vel reale SX [rad/s], linear.z = PWM SX
// angular.x = target DX, angular.y = vel reale DX [rad/s], angular.z = PWM DX
rcl_publisher_t pid_debug_publisher;
geometry_msgs__msg__Twist pid_debug_msg;

rcl_timer_t timer;

// --- Oggetti Motore (M1 = Sinistro/Enc0, M2 = Destro/Enc1) ---
Adafruit_MotorShield AFMS = Adafruit_MotorShield();
Adafruit_DCMotor *motor1 = AFMS.getMotor(1);
Adafruit_DCMotor *motor2 = AFMS.getMotor(2);

// --- Variabili di controllo condivise ---
volatile int16_t target_pwm1 = 0;
volatile int16_t target_pwm2 = 0;
volatile bool new_cmd = false;

int16_t last_pwm1 = 999; // Valore fittizio per forzare il primo aggiornamento
int16_t last_pwm2 = 999;

static unsigned long last_ping_time = 0;
static unsigned long last_cmd_time = 0;
// Watchdog di sicurezza CMD_TIMEOUT_MS = imposta il valore voluto in ms
const unsigned long CMD_TIMEOUT_MS = 1000; // Watchdog: ferma i motori se /cmd_vel sparisce

enum States {
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_ARMED,
  AGENT_DISCONNECTED
} state;

void set_single_motor(Adafruit_DCMotor *motor, int16_t pwm) {
  if (pwm > 0) {
    motor->run(FORWARD);
    motor->setSpeed(pwm > 255 ? 255 : pwm);
  } else if (pwm < 0) {
    motor->run(BACKWARD);
    motor->setSpeed(-pwm > 255 ? 255 : -pwm);
  } else {
    motor->setSpeed(0);
    motor->run(RELEASE);
  }
}

void stop_motors() {
  setpoint1 = 0;
  setpoint2 = 0;
  output1 = 0;
  output2 = 0;
  // Mettendo in MANUAL azzeriamo la memoria dell'integrale (anti-windup)
  pid1.SetMode(MANUAL);
  pid2.SetMode(MANUAL);
  set_single_motor(motor1, 0);
  set_single_motor(motor2, 0);
  last_pwm1 = 0;
  last_pwm2 = 0;
  new_cmd = false;
}

// Timer callback a 50Hz (20 ms): legge encoder, calcola velocità e aggiorna PID
void timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
    (void)last_call_time;
    if (timer == NULL) return;

    unsigned long now = millis();
    float dt = (now - prev_vel_time) / 1000.0f; // Tempo trascorso in secondi (~0.020 s)
    prev_vel_time = now;

    // 1. Lettura tick attuali
    int32_t curr_ticks0 = getEncoder0Ticks();
    int32_t curr_ticks1 = getEncoder1Ticks();

    // 2. Calcolo velocità reale delle ruote in RADIANTI AL SECONDO (rad/s)
    // NOTA: verifica il segno! Se con PWM > 0 la velocità risulta negativa, inverti il segno qui
    if (dt > 0.0f) {
        float delta_ticks0 = (float)(curr_ticks0 - prev_ticks0);
        float delta_ticks1 = (float)(curr_ticks1 - prev_ticks1);

        input1 = (delta_ticks0 * TICKS_TO_RAD) / dt;
        input2 = (delta_ticks1 * TICKS_TO_RAD) / dt;
    }
    prev_ticks0 = curr_ticks0;
    prev_ticks1 = curr_ticks1;

    // 3. Calcolo PID (confronta setpoint in rad/s con input in rad/s)
    pid1.Compute();
    pid2.Compute();

    // 4. Invia i PWM solo se il PID è attivo E siamo nello stato operativo AGENT_ARMED al loop principale (che gestisce l'I2C)
    if (state == AGENT_ARMED && pid1.GetMode() == AUTOMATIC) {
        target_pwm1 = (int16_t)output1;
        target_pwm2 = (int16_t)output2;
        new_cmd = true;
    }

    // 5. Pubblicazione tick encoder
    enc_msg.x = (double)curr_ticks0;
    enc_msg.y = (double)curr_ticks1;
    rcl_publish(&enc_publisher, &enc_msg, NULL);

    // 6. Pubblicazione telemetria PID (6 valori su Twist)
    pid_debug_msg.linear.x  = setpoint1; // Target SX [rad/s]
    pid_debug_msg.linear.y  = input1;    // Reale SX [rad/s]
    pid_debug_msg.linear.z  = output1;   // PWM SX [-255..255]
    pid_debug_msg.angular.x = setpoint2; // Target DX [rad/s]
    pid_debug_msg.angular.y = input2;    // Reale DX [rad/s]
    pid_debug_msg.angular.z = output2;   // PWM DX [-255..255]
    rcl_publish(&pid_debug_publisher, &pid_debug_msg, NULL);
}

// callback per armare/disarmare i motori tramite topic /arm
void arm_callback(const void *msgin) {
  const std_msgs__msg__Bool *msg = (const std_msgs__msg__Bool *)msgin;

  if (msg->data && state == AGENT_CONNECTED) {
    // Passaggio allo stato operativo
    stop_motors(); // Assicura partenza pulita con setpoint e integrali a 0
    last_cmd_time = millis();
    state = AGENT_ARMED;
    digitalWrite(LED_BUILTIN, HIGH); // LED fisso = ARMATO
  }
  else if (!msg->data && state == AGENT_ARMED) {
    // Disarmo immediato e ritorno in sicurezza
    stop_motors();
    state = AGENT_CONNECTED;
  }
}

// Callback /cmd_vel: converte v (m/s) e omega (rad/s) in velocità ruote (rad/s)
void twist_callback(const void *msgin) {
  // SICUREZZA: se non siamo nello stato AGENT_ARMED, ignora completamente il comando
  if (state != AGENT_ARMED) {
    return;
  }

  const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;
  last_cmd_time = millis();

  float v = (float)msg->linear.x;      // Velocità lineare richiesta [m/s]
  float omega = (float)msg->angular.z; // Velocità angolare richiesta [rad/s]

  // Cinematica inversa differential drive -> velocità angolare ruote [rad/s]
  // Se ruotando a sinistra/destra il robot gira al contrario, inverti i segni - e +
  float w_left  = (v - (omega * WHEEL_BASE_M / 2.0f)) / WHEEL_RADIUS_M; // M1
  float w_right = (v + (omega * WHEEL_BASE_M / 2.0f)) / WHEEL_RADIUS_M; // M2

  // Saturazione proporzionale solo se si supera il limite fisico MAX_WHEEL_RAD_S
  // In questo modo i tasti q/z/w/x/e/c di teleop_twist_keyboard modulano liberamente la velocità
  float max_w = max(fabsf(w_left), fabsf(w_right));
  if (max_w > MAX_WHEEL_RAD_S) {
    float scale = MAX_WHEEL_RAD_S / max_w;
    w_left  *= scale;
    w_right *= scale;
  }

  setpoint1 = w_left;
  setpoint2 = w_right;

  // Soglia di arresto (es. sotto 0.05 rad/s ferma i motori)
  if (fabsf((float)setpoint1) < 0.05f && fabsf((float)setpoint2) < 0.05f) {
      stop_motors();
  } else {
      pid1.SetMode(AUTOMATIC);
      pid2.SetMode(AUTOMATIC);
  }
}

void destroy_entities() {
  rmw_context_t * rmw_context = rcl_context_get_rmw_context(&support.context);
  (void) rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

  geometry_msgs__msg__Twist__fini(&msg_sub);
  std_msgs__msg__Bool__fini(&msg_arm);
  geometry_msgs__msg__Point__fini(&enc_msg);
  rcl_publisher_fini(&enc_publisher, &node);
  geometry_msgs__msg__Twist__fini(&pid_debug_msg);
  rcl_publisher_fini(&pid_debug_publisher, &node);
  rcl_timer_fini(&timer);
  rcl_subscription_fini(&subscriber, &node);
  rcl_subscription_fini(&arm_subscriber, &node);
  rclc_executor_fini(&executor);
  rcl_node_fini(&node);
  rclc_support_fini(&support);
}

bool create_entities() {
  allocator = rcl_get_default_allocator();

  if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) return false;
  if (rclc_node_init_default(&node, "arduino_diff_drive_node", "", &support) != RCL_RET_OK) return false;

  // Subscriber /cmd_vel
  if (rclc_subscription_init_default(
        &subscriber, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "cmd_vel") != RCL_RET_OK) return false;
  geometry_msgs__msg__Twist__init(&msg_sub);

  // Subscriber /arm
  if (rclc_subscription_init_default(
        &arm_subscriber, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
        "arm") != RCL_RET_OK) return false;
  std_msgs__msg__Bool__init(&msg_arm);

  // Publisher /encoder_ticks
  geometry_msgs__msg__Point__init(&enc_msg);
  if (rclc_publisher_init_default(
        &enc_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Point),
        "encoder_ticks") != RCL_RET_OK) return false;

  // Inizializzazione messaggio Twist per /pid_debug
  geometry_msgs__msg__Twist__init(&pid_debug_msg);

  // Publisher /pid_debug
  if (rclc_publisher_init_default(
        &pid_debug_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "pid_debug") != RCL_RET_OK) return false;

  // Timer a 50Hz (20 ms)
  const unsigned int timer_timeout = 20;
  if (rclc_timer_init_default(
        &timer, &support,
        RCL_MS_TO_NS(timer_timeout),
        timer_callback) != RCL_RET_OK) return false;

  // Executor con 3 handles (2 subscriber + 1 timer)
  if (rclc_executor_init(&executor, &support.context, 3, &allocator) != RCL_RET_OK) return false;
  rclc_executor_add_subscription(&executor, &subscriber, &msg_sub, &twist_callback, ON_NEW_DATA);
  rclc_executor_add_subscription(&executor, &arm_subscriber, &msg_arm, &arm_callback, ON_NEW_DATA);
  rclc_executor_add_timer(&executor, &timer);

  return true;
}

void setup() {
    set_microros_transports();

    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, LOW);

    // 1. Prima inizializza I2C e la Motor Shield
    Wire.begin();
    Wire.setClock(100000);
    AFMS.begin();

    // 2. Poi inizializza i due timer GPT a 32 bit
    setupGPT_QEI();

    // Configurazione PID
    pid1.SetOutputLimits(-255, 255);
    pid2.SetOutputLimits(-255, 255);
    pid1.SetSampleTime(PID_SAMPLE_TIME_MS);
    pid2.SetSampleTime(PID_SAMPLE_TIME_MS);
    pid1.SetMode(MANUAL); // Parte spento finché non arriva un comando
    pid2.SetMode(MANUAL);

    prev_vel_time = millis();
    state = WAITING_AGENT;
}

void loop() {
  switch (state) {
    case WAITING_AGENT:
      if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
        state = AGENT_AVAILABLE;
      } else {
        // Lampeggio veloce (100ms): in ricerca Agent microros
        digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
        delay(100);
      }
      break;

    case AGENT_AVAILABLE:
      if (create_entities()) {
        stop_motors(); // Assicura motori fermi all'ingresso in CONNECTED
        state = AGENT_CONNECTED;
      } else {
        state = WAITING_AGENT;
      }
      break;

    // ---------------------------------------------------------------------
    // STATO: CONNESSO MA DISARMATO (Sicurezza: motori bloccati)
    // ---------------------------------------------------------------------
    case AGENT_CONNECTED:
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));

      // Lampeggio lento (ogni 500ms) per indicare visivamente: "Connesso ma in sicurezza"
      static unsigned long last_blink_time = 0;
      if (millis() - last_blink_time > 500) {
        last_blink_time = millis();
        digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
      }

      // Ping di verifica connessione ogni 1000 ms
      if (millis() - last_ping_time > 1000) {
        last_ping_time = millis();
        if (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {
          state = AGENT_DISCONNECTED;
        }
      }
      break;

    // ---------------------------------------------------------------------
    // STATO: OPERATIVO E ARMATO (Accetta comandi motori)
    // ---------------------------------------------------------------------
    case AGENT_ARMED:
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));

      // Aggiorna i motori via I2C
      if (new_cmd) {
        new_cmd = false;

        int16_t p1 = target_pwm1;
        int16_t p2 = target_pwm2;

        if (p1 != last_pwm1) {
          set_single_motor(motor1, p1);
          last_pwm1 = p1;
        }
        if (p2 != last_pwm2) {
          set_single_motor(motor2, p2);
          last_pwm2 = p2;
        }
      }

      // Watchdog: ferma i motori se /cmd_vel sparisce per oltre CMD_TIMEOUT_MS
      if (millis() - last_cmd_time > CMD_TIMEOUT_MS && (pid1.GetMode() == AUTOMATIC || last_pwm1 != 0 || last_pwm2 != 0)) {
        stop_motors();
      }

      // Ping di verifica connessione ogni 1000 ms
      if (millis() - last_ping_time > 1000) {
        last_ping_time = millis();
        if (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {
          state = AGENT_DISCONNECTED;
        }
      }
      break;

    case AGENT_DISCONNECTED:
      digitalWrite(LED_BUILTIN, LOW);
      stop_motors();
      destroy_entities();
      state = WAITING_AGENT;
      break;
  }
}