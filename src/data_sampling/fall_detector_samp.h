#ifndef FALL_DETECTOR_SAMP_H_
#define FALL_DETECTOR_SAMP_H_

#include "contiki.h"
#include <stdint.h>
#include <stdbool.h>

#define WINDOW_SIZE           35
#define MIN_BUFFER_SAMPLES    70
#define FIFO_SIZE             128
#define FIFO_MASK             (FIFO_SIZE - 1)

#define THRESH_ACCEL_MEAN_ABS     4.5f
#define THRESH_GYRO_MEAN_ABS      300.0f
#define THRESH_ACCEL_JUMP         1.5f
#define THRESH_GYRO_JUMP          200.0f
#define THRESH_STILL_VAR_ACCEL    0.05f
#define STILLNESS_WINDOW_SAMP     100

typedef enum {
  STATE_IDLE,
  STATE_WAIT_IMPACT,
  STATE_POST_IMPACT_STILLNESS
} fall_state_t;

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

// Estructura para exportar métricas de la detección a la consola/plotter
typedef struct {
  float accel_curr_mean;
  float gyro_curr_mean;
  float accel_prev_mean;
  float gyro_prev_mean;
  float accel_jump;
  float gyro_jump;
  float stillness_var;
  uint8_t current_state;
} fall_metrics_t;

float float_abs(float val);

void fall_detector_init(fall_detector_t *detector);

bool fall_detector_process_sample(fall_detector_t *detector, float accel, float gyro,
                                  bool *fall_event_triggered, bool *stillness_event_triggered,
                                  fall_metrics_t *metrics);

#endif /* FALL_DETECTOR_H_ */