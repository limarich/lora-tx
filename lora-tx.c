#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "pico/binary_info.h"
#include <math.h>
#include "imu.h"
#include "aht20.h"
#include "rm95.h"

// I2C
#define I2C_PORT_AHT20 i2c0
#define I2C_PORT_IMU i2c0
#define I2C_SDA 0
#define I2C_SCL 1

// LED
#define LED_RED 13   // pino do led vermelho
#define LED_BLUE 12  // pino do led azul
#define LED_GREEN 11 // pino do led verde

void i2c_setup(i2c_inst_t *i2c)
{
    i2c_init(i2c, 400 * 1000);
    gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA);
    gpio_pull_up(I2C_SCL);
}

void led_setup(uint pin)
{
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_OUT);
    gpio_put(pin, 0);
}

int main()
{
    stdio_init_all();

    // Inicializa os LEDs
    led_setup(LED_RED);
    led_setup(LED_BLUE);
    led_setup(LED_GREEN);

    // Inicializa o IMU
    i2c_setup(I2C_PORT_IMU);
    bi_decl(bi_2pins_with_func(I2C_SDA, I2C_SCL, GPIO_FUNC_I2C));

    imu_data_t imu;
    char str_roll[20];
    char str_pitch[20];

    // Inicializa o AHT20
    i2c_setup(I2C_PORT_AHT20);
    aht20_reset(I2C_PORT_AHT20);
    aht20_init(I2C_PORT_AHT20);

    AHT20_Data aht_data;

    //  LoRa: init de HW + modem
    if (!lora_hw_init())
    {
        gpio_put(LED_RED, 1);

        printf("Falha HW LoRa\n");
        while (1)
            sleep_ms(1000);
    }
    // BW=125k, SF=7, CR=4/5, CRC on, potência mediana no PA_BOOST, preâmbulo 8, sync público 0x34
    if (!lora_init_915(BANDWIDTH_125K, SPREADING_7, ERROR_CODING_4_5, true, PA_MED_BOOST, 8, 0x34))
    {
        gpio_put(LED_RED, 1);
        gpio_put(LED_BLUE, 1);
        printf("Falha init LoRa\n");
        while (1)
            sleep_ms(1000);
    }

    char msg[64];
    while (true)
    {
        imu_read(&imu); // Lê os dados do IMU

        float gx = imu.gyro[0] / 131.0f;
        float gy = imu.gyro[1] / 131.0f;
        float gz = imu.gyro[2] / 131.0f;

        float ax = imu.accel[0];
        float ay = imu.accel[1];
        float az = imu.accel[2];

        float roll = atan2(ay, az) * 180.0f / M_PI;
        float pitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0f / M_PI;

        snprintf(str_roll, sizeof(str_roll), "Roll: %.2f", roll);
        snprintf(str_pitch, sizeof(str_pitch), "Pitch: %.2f", pitch);

        printf("Dados do IMU:\n");
        printf("Gyro: [%.2f, %.2f, %.2f] LSB\n", gx, gy, gz);
        printf("Accel: [%.2f, %.2f, %.2f] g\n", ax, ay, az);
        printf("%s\n", str_roll);
        printf("%s\n", str_pitch);
        printf("-=-=-=-=-=-=-=-=-=-=-=\n");

        // Lê os dados do AHT20
        if (aht20_read(I2C_PORT_AHT20, &aht_data))
        {
            printf("Dados do AHT20:\n");
            printf("Temperatura: %.2f C\n", aht_data.temperature);
            printf("Umidade: %.2f %%\n", aht_data.humidity);
            printf("-=-=-=-=-=-=-=-=-=-=-=\n");
        }

        int n = snprintf(msg, sizeof msg, "T=%.1fC H=%.1f%% ax=%.2f ay=%.2f az=%.2f",
                         aht_data.temperature, aht_data.humidity, imu.accel[0], imu.accel[1], imu.accel[2]);

        gpio_put(LED_GREEN, 1);
        bool ok = lora_send_blocking((const uint8_t *)msg, (uint8_t)n, 2000); // TX e espera TxDone
        printf("LoRa TX: %s | \"%s\"\n", ok ? "OK" : "ERRO/timeout", msg);

        printf("Lora TX running...\n");
        sleep_ms(100);
        gpio_put(LED_GREEN, 0);
    }
}
