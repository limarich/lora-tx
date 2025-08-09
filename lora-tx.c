#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "pico/binary_info.h"
#include <math.h>
#include "imu.h"
#include "aht20.h"

// I2C
#define I2C_PORT_AHT20 i2c0
#define I2C_PORT_IMU i2c0
#define I2C_SDA 0
#define I2C_SCL 1

void i2c_setup(i2c_inst_t *i2c)
{
    i2c_init(i2c, 400 * 1000);
    gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA);
    gpio_pull_up(I2C_SCL);
}

int main()
{
    stdio_init_all();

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

        printf("Lora TX running...\n");
        sleep_ms(1000);
    }
}
