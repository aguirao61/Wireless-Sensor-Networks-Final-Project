#include "fall_detector.h"

// Inserción en búfer circular FIFO
static void fifo_push(fifo_buffer_t *fifo, float val) {
  fifo->data[fifo->head] = val;
  fifo->head = (fifo->head + 1) & FIFO_MASK;

  if(fifo->count < FIFO_SIZE) {
    fifo->count++;
  } else {
    fifo->tail = (fifo->tail + 1) & FIFO_MASK;
  }
}

// Lectura relativa hacia atrás (0 = muestra más reciente, 1 = inmediatamente anterior, ...)
static float fifo_peek_back(const fifo_buffer_t *fifo, uint16_t steps_back) {
  if(steps_back >= fifo->count) return 0.0f;
  uint16_t idx = (fifo->head - 1 - steps_back) & FIFO_MASK;
  return fifo->data[idx];
}

// Calcula la media de una sub-ventana dentro del búfer
static float calculate_subwindow_mean(const fifo_buffer_t *fifo, uint16_t start_offset, uint16_t length) {
  float sum = 0.0f;
  for(uint16_t i = 0; i < length; i++) {
    sum += fifo_peek_back(fifo, start_offset + i);
  }
  return sum / length;
}

// Calcula la varianza para la fase de inmovilidad post-caída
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

// Retorna un valor absoluto para flotantes sin depender de math.h
static float float_abs(float val) {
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

/**
 * @brief Procesa las muestras del IMU.
 * @param fall_event_triggered Salida: Se pone a true en el instante exacto en que se detecta el salto/caída.
 * @param stillness_event_triggered Salida: Se pone a true cuando se confirma inmovilidad tras la caída.
 */
bool fall_detector_process_sample(fall_detector_t *detector, float accel, float gyro, 
                                  bool *fall_event_triggered, bool *stillness_event_triggered) {
  *fall_event_triggered = false;
  *stillness_event_triggered = false;

  // 1. Guardar la muestra actual en ambos búferes
  fifo_push(&detector->accel_fifo, accel);
  fifo_push(&detector->gyro_fifo, gyro);

  // Esperar a acumular al menos 70 muestras para poder comparar dos ventanas de 35
  if(detector->accel_fifo.count < MIN_BUFFER_SAMPLES) {
    return false;
  }

  switch(detector->state) {

    case STATE_IDLE: {
      // 1.1 Calcular medias actuales (muestras 0 a 34)
      float accel_current_mean = calculate_subwindow_mean(&detector->accel_fifo, 0, WINDOW_SIZE);
      float gyro_current_mean = calculate_subwindow_mean(&detector->gyro_fifo, 0, WINDOW_SIZE);

      // 1.2 Calcular medias anteriores (muestras 35 a 69)
      float accel_prev_mean = calculate_subwindow_mean(&detector->accel_fifo, WINDOW_SIZE, WINDOW_SIZE);
      float gyro_prev_mean = calculate_subwindow_mean(&detector->gyro_fifo, WINDOW_SIZE, WINDOW_SIZE);

      // 1.3 Calcular salto absoluto entre las dos ventanas
      float accel_jump = float_abs(accel_current_mean - accel_prev_mean);
      float gyro_jump = float_abs(gyro_current_mean - gyro_prev_mean);

      // 1.4 Verificación de condiciones de caída
      bool high_level_condition = (accel_current_mean > THRESH_ACCEL_MEAN_ABS) || 
                                  (gyro_current_mean > THRESH_GYRO_MEAN_ABS);

      bool jump_condition = (accel_jump > THRESH_ACCEL_JUMP) || 
                            (gyro_jump > THRESH_GYRO_JUMP);

      // Paso 3: Confirmación de caída por medias / salto
      if(high_level_condition || jump_condition) {
        *fall_event_triggered = true; // 🚨 Notificación 1: Caída detectada
        detector->state = STATE_WAIT_IMPACT;
      }
      break;
    }

    case STATE_WAIT_IMPACT:
      // TODO: Comprobación específica del impacto intermedio si se requiere.
      // Actualmente pasa directamente a monitorear la inmovilidad post-caída.
      detector->state = STATE_POST_IMPACT_STILLNESS;
      detector->stillness_counter = 0;
      break;

    case STATE_POST_IMPACT_STILLNESS:
      detector->stillness_counter++;

      // Paso 4: Esperar la ventana completa de inmovilidad post-caída
      if(detector->stillness_counter >= STILLNESS_WINDOW_SAMP) {
        float var_accel = calculate_variance(&detector->accel_fifo, STILLNESS_WINDOW_SAMP);

        if(var_accel < THRESH_STILL_VAR_ACCEL) {
          *stillness_event_triggered = true; // 🚨 Notificación 2: Persona inerte / inmóvil
        }

        // Reiniciar máquina a estado inicial
        detector->state = STATE_IDLE;
      }
      break;

    default:
      detector->state = STATE_IDLE;
      break;
  }

  return (*fall_event_triggered || *stillness_event_triggered);
}