#include "contiki.h"

// 6LowPAN libs
#include "net/routing/routing.h"
#include "net/netstack.h"
#include "net/ipv6/simple-udp.h"
#include "net/ipv6/uiplib.h"

// port defines
#define UDP_CLIENT_PORT 8765
#define UDP_SERVER_PORT 5678

// LED states
#define LED_ON 1
#define LED_OFF 0

// message definition
#define MY_MESSAGE "CLIENT: Message sent to the server"
#define RECURRING_MESSAGE "recurring call"
#define CONEXION_ESTABLISHED "CLIENT: Conexion with the server established"

// imu logic defines
#define FALL_MSG "CLIENT: FALL DETECTED"
#define ACCEL_IMPACT_THRESHOLD_G 2.6f
#define GYRO_ROTATION_THRESHOLD_DPS 250.0f
#define FALL_COOLDOWN_TICKS (CLOCK_SECOND * 5)
#define SAMPLE_SIZE (120)

// normal includes
#include <stdio.h> /* For printf() */
#include <stdlib.h>
#include "leds.h"
#include "serial-line.h"
#include "string.h"

// includes cookies
#include "efr32mg12p432f1024gl125.h"
#include "em_cmu.h"
#include "em_emu.h"
#include "si7021.h"
#include "board_cookie.h"
#include "util.h"
#include "imu.h"        // For IMU
#include "icm20648.h"   // For IMU

/*---------------------------------------------------------------------------*/
PROCESS(udp_client_proc, "client proc");
AUTOSTART_PROCESSES(&udp_client_proc);

/*---------------------------------------------------------------------------*/

// sqrt function to avoid math.h as its very heavy. additional header option: fr_math
float my_sqrt(float x) {
    if (x < 0) return -1.0; // NaN equivalente
    if (x == 0) return 0.0;
    float y = x;
    float prev;
    do {
        prev = y;
        y = 0.5 * (y + x / y);
    } while (y - prev > 1e-12 * y || prev - y > 1e-12 * y);
    return y;
}

// accelerometer and gyropscope setup
// Configuración optimizada sin calibración bloqueante ni congelación de registros
uint8_t imuSetup(uint8_t enable_calibration)
{
    static uint32_t status;

    // 1. Inicializar periférico
    status = ICM20648_init();
    if (status != ICM20648_OK) {
        printf("CLIENT: ICM20648 init failed (%lu)\n", (unsigned long)status);
        return 0;
    }

    // 2. Habilitar acelerómetro y giroscopio
    status = ICM20648_sensorEnable(true, true, false);
    if (status != ICM20648_OK) {
        printf("CLIENT: IMU sensorEnable failed (%lu)\n", (unsigned long)status);
        return 0;
    }

    // OMITIMOS LA CALIBRACIÓN (enable_calibration = 0) para no bloquear offsets en registros

    // 3. Forzar modo de lectura continua
    status = ICM20648_cycleModeEnable(false);
    if (status != ICM20648_OK) {
        printf("CLIENT: IMU cycleModeEnable failed (%lu)\n", (unsigned long)status);
        return 0;
    }

    // 4. Configurar tasas de muestreo y ancho de banda
    ICM20648_sampleRateSet(100.0f);

    status = ICM20648_accelBandwidthSet(ICM20648_ACCEL_BW_50HZ);
    if (status != ICM20648_OK) return 0;

    status = ICM20648_gyroBandwidthSet(ICM20648_GYRO_BW_51HZ);
    if (status != ICM20648_OK) return 0;

    // 5. Configurar rangos dinámicos
    status = ICM20648_accelFullscaleSet(ICM20648_ACCEL_FULLSCALE_8G);
    if (status != ICM20648_OK) return 0;

    status = ICM20648_gyroFullscaleSet(ICM20648_GYRO_FULLSCALE_500DPS);
    if (status != ICM20648_OK) return 0;

    printf("CLIENT: ICM20648 ready (Live dynamic sampling)\n");
    return 1;
}

// sensor setup
void sensorSetup(void) {
    GPIO_PinModeSet(gpioPortF, 9, gpioModePushPull, 1);
    GPIO_PinOutSet(gpioPortF, 9);
    I2CSPM_Init_TypeDef i2cspmInit = I2CSPM_INIT_DEFAULT;
    I2CSPM_Init(&i2cspmInit);
    SI7021_init();
}

/*---------------------------------------------------------------------------*/
PROCESS_THREAD(udp_client_proc, ev, data)
{
    static int buffer_control_aux = 0;
    static uint8_t is_imu_success = 0;

    static struct etimer setup_timer;
    static struct etimer imu_poll_timer;

    static float accel[3] = {0.0f, 0.0f, 0.0f};
    static float gyro[3]  = {0.0f, 0.0f, 0.0f};

    PROCESS_BEGIN();

    printf("Start sampling wait\n");

    etimer_set(&setup_timer, CLOCK_SECOND * 5);
    PROCESS_WAIT_EVENT_UNTIL(etimer_expired(&setup_timer));
    etimer_stop(&setup_timer);

    printf("Wait finished. Starting IMU setup...\n");

    // LLAMADA CLAVE: Pasar 0 para NO aplicar bias fijo
    is_imu_success = imuSetup(0);

    if (is_imu_success) {
        printf("IMU setup successful. Starting %d live samples\n", SAMPLE_SIZE);

        // 2 second wait before meassuring
        etimer_set(&setup_timer, CLOCK_SECOND * 2);
        PROCESS_WAIT_EVENT_UNTIL(etimer_expired(&setup_timer));
        etimer_stop(&setup_timer);

        etimer_set(&imu_poll_timer, CLOCK_SECOND / 50);

        while (buffer_control_aux < SAMPLE_SIZE) {
            PROCESS_WAIT_EVENT_UNTIL(etimer_expired(&imu_poll_timer));

            // Leer registros actualizados
            if (ICM20648_accelDataRead(accel) == ICM20648_OK &&
                ICM20648_gyroDataRead(gyro) == ICM20648_OK) {

                float a_mag = my_sqrt(accel[0]*accel[0] + accel[1]*accel[1] + accel[2]*accel[2]);
                float g_mag = my_sqrt(gyro[0]*gyro[0] + gyro[1]*gyro[1] + gyro[2]*gyro[2]);

                buffer_control_aux++;

                int a_int = (int)a_mag;
                int a_frac = (int)((a_mag - a_int) * 100);
                if (a_frac < 0) a_frac = -a_frac;

                int g_int = (int)g_mag;
                int g_frac = (int)((g_mag - g_int) * 100);
                if (g_frac < 0) g_frac = -g_frac;

                printf("Sample number %d: accel = %d.%02d gyro = %d.%02d\n",
                       buffer_control_aux, a_int, a_frac, g_int, g_frac);
            }

            etimer_reset(&imu_poll_timer);
        }

        etimer_stop(&imu_poll_timer);
        printf("Sampling finished. Total samples taken: %d\n", buffer_control_aux);
    }

    PROCESS_END();
}

/*---------------------------------------------------------------------------*/