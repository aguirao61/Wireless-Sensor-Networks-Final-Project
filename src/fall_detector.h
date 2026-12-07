#ifndef FALL_DETECTOR_H_
#define FALL_DETECTOR_H_

#include "contiki.h"
#include <stdint.h>
#include <stdbool.h>

// --- DIMENSIONES Y TAMAÑOS ---
#define WINDOW_SIZE           35   // Tamaño de cada ventana de promediado
#define MIN_BUFFER_SAMPLES    70   // Requiere 2 ventanas completas (35 actuales + 35 anteriores)

// El búfer FIFO debe poder albergar al menos 70 muestras + la ventana de stillness.
// Potencia de 2 recomendada para bitmask: 128
#define FIFO_SIZE             128 
#define FIFO_MASK             (FIFO_SIZE - 1)

// --- UMBRALES DE EVALUACIÓN ---
#define THRESH_ACCEL_MEAN_ABS     4.5f   // Umbral de magnitud media de aceleración [g]
#define THRESH_GYRO_MEAN_ABS      300.0f // Umbral de velocidad angular media [deg/s]

#define THRESH_ACCEL_JUMP         1.5f   // Salto entre media actual y anterior en accel [g]
#define THRESH_GYRO_JUMP          200.0f // Salto entre media actual y anterior en gyro [deg/s]

#define THRESH_STILL_VAR_ACCEL    0.05f  // Varianza máxima permitida para inmovilidad post-caída [g^2]
#define STILLNESS_WINDOW_SAMP     100    // Ventana de evaluación post-impacto (~2s a 50 Hz)

// --- ESTADOS DE LA MÁQUINA ---
typedef enum {
  STATE_IDLE,
  STATE_WAIT_IMPACT,
  STATE_POST_IMPACT_STILLNESS
} fall_state_t;

// --- ESTRUCTURAS ---
typedef struct {
  float data[FIFO_SIZE];
  uint16_t head;
  uint16_t tail;
  uint16_t count;
} fifo_buffer_t;

typedef struct {
  fall_state_t state;
  uint32_t stillness_counter;
  fifo_buffer_t accel_fifo;
  fifo_buffer_t gyro_fifo;
} fall_detector_t;

// Prototipos de funciones
void fall_detector_init(fall_detector_t *detector);
bool fall_detector_process_sample(fall_detector_t *detector, float accel, float gyro, bool *fall_event_triggered, bool *stillness_event_triggered);

#endif /* FALL_DETECTOR_H_ */