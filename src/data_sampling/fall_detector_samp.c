#include "fall_detector_samp.h"

static void fifo_push(fifo_buffer_t *fifo, float val) {
  fifo->data[fifo->head] = val;
  fifo->head = (fifo->head + 1) & FIFO_MASK;

  if(fifo->count < FIFO_SIZE) {
    fifo->count++;
  } else {
    fifo->tail = (fifo->tail + 1) & FIFO_MASK;
  }
}

static float fifo_peek_back(const fifo_buffer_t *fifo, uint16_t steps_back) {
  if(steps_back >= fifo->count) return 0.0f;
  uint16_t idx = (fifo->head - 1 - steps_back) & FIFO_MASK;
  return fifo->data[idx];
}

static float calculate_subwindow_mean(const fifo_buffer_t *fifo, uint16_t start_offset, uint16_t length) {
  float sum = 0.0f;
  for(uint16_t i = 0; i < length; i++) {
    sum += fifo_peek_back(fifo, start_offset + i);
  }
  return sum / length;
}

static float calculate_variance(const fifo_buffer_t *fifo, uint16_t samples_count) {
  if(fifo->count < samples_count) return 1.0f;

  float sum = 0.0f;
  for(uint16_t i = 0; i < samples_count; i++) {
    sum += fifo_peek_back(fifo, i);
  }
  float mean = sum / samples_count;

  float variance = 0.0f;
  for(uint16_t i = 0; i < samples_count; i++) {
    float diff = fifo_peek_back(fifo, i) - mean;
    variance += diff * diff;
  }
  return variance / samples_count;
}

float float_abs(float val) {
  return (val < 0.0f) ? -val : val;
}

void fall_detector_init(fall_detector_t *detector) {
  detector->state = STATE_IDLE;
  detector->stillness_counter = 0;

  detector->accel_fifo.head = 0;
  detector->accel_fifo.tail = 0;
  detector->accel_fifo.count = 0;

  detector->gyro_fifo.head = 0;
  detector->gyro_fifo.tail = 0;
  detector->gyro_fifo.count = 0;
}

bool fall_detector_process_sample(fall_detector_t *detector, float accel, float gyro,
                                  bool *fall_event_triggered, bool *stillness_event_triggered,
                                  fall_metrics_t *metrics) {
  *fall_event_triggered = false;
  *stillness_event_triggered = false;

  fifo_push(&detector->accel_fifo, accel);
  fifo_push(&detector->gyro_fifo, gyro);

  // Inicializar métricas si se pasa el puntero
  if(metrics) {
    metrics->accel_curr_mean = 0.0f;
    metrics->gyro_curr_mean  = 0.0f;
    metrics->accel_prev_mean = 0.0f;
    metrics->gyro_prev_mean  = 0.0f;
    metrics->accel_jump      = 0.0f;
    metrics->gyro_jump       = 0.0f;
    metrics->stillness_var   = 0.0f;
    metrics->current_state   = (uint8_t)detector->state;
  }

  if(detector->accel_fifo.count < MIN_BUFFER_SAMPLES) {
    return false;
  }

  // 1.1 Medias actuales
  float accel_current_mean = calculate_subwindow_mean(&detector->accel_fifo, 0, WINDOW_SIZE);
  float gyro_current_mean  = calculate_subwindow_mean(&detector->gyro_fifo, 0, WINDOW_SIZE);

  // 1.2 Medias anteriores
  float accel_prev_mean = calculate_subwindow_mean(&detector->accel_fifo, WINDOW_SIZE, WINDOW_SIZE);
  float gyro_prev_mean  = calculate_subwindow_mean(&detector->gyro_fifo, WINDOW_SIZE, WINDOW_SIZE);

  // 1.3 Saltos absolutos
  float accel_jump = float_abs(accel_current_mean - accel_prev_mean);
  float gyro_jump  = float_abs(gyro_current_mean - gyro_prev_mean);

  // Exportar métricas calculadas
  if(metrics) {
    metrics->accel_curr_mean = accel_current_mean;
    metrics->gyro_curr_mean  = gyro_current_mean;
    metrics->accel_prev_mean = accel_prev_mean;
    metrics->gyro_prev_mean  = gyro_prev_mean;
    metrics->accel_jump      = accel_jump;
    metrics->gyro_jump       = gyro_jump;
  }

  switch(detector->state) {

    case STATE_IDLE: {
      bool high_level_condition = (accel_current_mean > THRESH_ACCEL_MEAN_ABS) ||
                                  (gyro_current_mean > THRESH_GYRO_MEAN_ABS);

      bool jump_condition = (accel_jump > THRESH_ACCEL_JUMP) ||
                            (gyro_jump > THRESH_GYRO_JUMP);

      if(high_level_condition || jump_condition) {
        *fall_event_triggered = true;
        detector->state = STATE_WAIT_IMPACT;
      }
      break;
    }

    case STATE_WAIT_IMPACT:
      detector->state = STATE_POST_IMPACT_STILLNESS;
      detector->stillness_counter = 0;
      break;

    case STATE_POST_IMPACT_STILLNESS: {
      detector->stillness_counter++;
      float var_accel = calculate_variance(&detector->accel_fifo, STILLNESS_WINDOW_SAMP);

      if(metrics) {
        metrics->stillness_var = var_accel;
      }

      if(detector->stillness_counter >= STILLNESS_WINDOW_SAMP) {
        if(var_accel < THRESH_STILL_VAR_ACCEL) {
          *stillness_event_triggered = true;
        }
        detector->state = STATE_IDLE;
      }
      break;
    }

    default:
      detector->state = STATE_IDLE;
      break;
  }

  if(metrics) {
    metrics->current_state = (uint8_t)detector->state;
  }

  return (*fall_event_triggered || *stillness_event_triggered);
}