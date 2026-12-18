#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/i2c.h>
#include <linux/delay.h>
#include <linux/workqueue.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#define MPU6050_WHO_AM_I      0x75
#define MPU6050_ID            0x68
#define MPU6050_PWR_MGMT_1    0x6B
#define MPU6050_ACCEL_CONFIG  0x1C
#define MPU6050_GYRO_CONFIG   0x1B
#define MPU6050_ACCEL_XOUT_H  0x3B

#define SAMPLE_INTERVAL_MS    500
#define SAMPLE_COUNT          40

struct mpu6050_data {
    struct i2c_client *client;
    struct delayed_work work;
    unsigned int count;
};

/* Initialize sensor */
static int mpu6050_init_sensor(struct i2c_client *client)
{
    int ret;

    /* Wake up MPU6050 */
    ret = i2c_smbus_write_byte_data(
        client, MPU6050_PWR_MGMT_1, 0x01);

    if (ret < 0)
        return ret;

    msleep(100);

    /* Accelerometer: +/- 2g */
    ret = i2c_smbus_write_byte_data(
        client, MPU6050_ACCEL_CONFIG, 0x00);

    if (ret < 0)
        return ret;

    /* Gyroscope: +/- 250 dps */
    ret = i2c_smbus_write_byte_data(
        client, MPU6050_GYRO_CONFIG, 0x00);

    if (ret < 0)
        return ret;

    dev_info(&client->dev,
             "MPU6050 initialized successfully\n");

    return 0;
}

/* Read six-axis sensor data */
static void mpu6050_read_work(struct work_struct *work)
{
    struct mpu6050_data *data =
        container_of(to_delayed_work(work),
                     struct mpu6050_data, work);

    struct i2c_client *client = data->client;

    u8 buf[14];
    s16 ax, ay, az;
    s16 gx, gy, gz;
    int ret;

    ret = i2c_smbus_read_i2c_block_data(
        client, MPU6050_ACCEL_XOUT_H,
        sizeof(buf), buf);

    if (ret != sizeof(buf)) {
        dev_err(&client->dev,
                "Sensor read failed: %d\n", ret);
        goto next_sample;
    }

    /* Accelerometer */
    ax = (s16)get_unaligned_be16(&buf[0]);
    ay = (s16)get_unaligned_be16(&buf[2]);
    az = (s16)get_unaligned_be16(&buf[4]);

    /* Skip temperature bytes 6 and 7 */

    /* Gyroscope */
    gx = (s16)get_unaligned_be16(&buf[8]);
    gy = (s16)get_unaligned_be16(&buf[10]);
    gz = (s16)get_unaligned_be16(&buf[12]);

    dev_info(&client->dev,
             "ACCEL[X:%d Y:%d Z:%d] GYRO[X:%d Y:%d Z:%d]\n",
             ax, ay, az, gx, gy, gz);

next_sample:
    data->count++;

    if (data->count < SAMPLE_COUNT)
        schedule_delayed_work(&data->work,
            msecs_to_jiffies(SAMPLE_INTERVAL_MS));
    else
        dev_info(&client->dev,
                 "Sampling completed\n");
}

/* Probe function */
static int mpu6050_probe(struct i2c_client *client)
{
    struct mpu6050_data *data;
    int ret;

    dev_info(&client->dev,
             "MPU6050 V2 probe started\n");

    if (!i2c_check_functionality(client->adapter,
            I2C_FUNC_SMBUS_BYTE_DATA |
            I2C_FUNC_SMBUS_READ_I2C_BLOCK))
        return -EOPNOTSUPP;

    ret = i2c_smbus_read_byte_data(
        client, MPU6050_WHO_AM_I);

    if (ret < 0)
        return ret;

    dev_info(&client->dev,
             "WHO_AM_I = 0x%02x\n", ret);

    if (ret != MPU6050_ID)
        return -ENODEV;

    data = devm_kzalloc(&client->dev,
                        sizeof(*data), GFP_KERNEL);

    if (!data)
        return -ENOMEM;

    data->client = client;
    i2c_set_clientdata(client, data);

    ret = mpu6050_init_sensor(client);

    if (ret < 0) {
        dev_err(&client->dev,
                "Initialization failed: %d\n", ret);
        return ret;
    }

    INIT_DELAYED_WORK(&data->work,
                      mpu6050_read_work);

    schedule_delayed_work(&data->work,
                          msecs_to_jiffies(500));

    return 0;
}

/* Remove function */
static void mpu6050_remove(struct i2c_client *client)
{
    struct mpu6050_data *data =
        i2c_get_clientdata(client);

    cancel_delayed_work_sync(&data->work);

    if (i2c_smbus_write_byte_data(
            client, MPU6050_PWR_MGMT_1, 0x40) < 0)
        dev_warn(&client->dev,
                 "Failed to enter sleep mode\n");

    dev_info(&client->dev,
             "MPU6050 V2 driver removed\n");
}

static const struct i2c_device_id mpu6050_id[] = {
    { "my_mpu6050", 0 },
    { }
};

MODULE_DEVICE_TABLE(i2c, mpu6050_id);

static struct i2c_driver mpu6050_driver = {
    .driver = {
        .name = "my_mpu6050",
    },
    .probe = mpu6050_probe,
    .remove = mpu6050_remove,
    .id_table = mpu6050_id,
};

module_i2c_driver(mpu6050_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Kevin Hung");
MODULE_DESCRIPTION("MPU6050 Six-Axis I2C Driver V2");
MODULE_VERSION("2.0");
