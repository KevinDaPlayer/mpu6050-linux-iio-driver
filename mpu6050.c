#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/i2c.h>
#include <linux/delay.h>
#include <linux/mutex.h>
#include <linux/iio/iio.h>

/* MPU6050 registers */
#define MPU6050_WHO_AM_I      0x75
#define MPU6050_ID            0x68
#define MPU6050_PWR_MGMT_1    0x6B
#define MPU6050_ACCEL_CONFIG  0x1C
#define MPU6050_GYRO_CONFIG   0x1B

#define MPU6050_ACCEL_XOUT_H  0x3B
#define MPU6050_ACCEL_YOUT_H  0x3D
#define MPU6050_ACCEL_ZOUT_H  0x3F

#define MPU6050_GYRO_XOUT_H   0x43
#define MPU6050_GYRO_YOUT_H   0x45
#define MPU6050_GYRO_ZOUT_H   0x47

/* Private driver data */
struct mpu6050_data {
    struct i2c_client *client;
    struct mutex lock;
};

/* Initialize sensor */
static int mpu6050_init_sensor(struct i2c_client *client)
{
    int ret;

    /* Wake up sensor */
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

    /* Gyroscope: +/- 500 degrees/sec */
    ret = i2c_smbus_write_byte_data(
        client, MPU6050_GYRO_CONFIG, 0x08);

    if (ret < 0)
        return ret;

    dev_info(&client->dev,
             "MPU6050 sensor initialized\n");

    return 0;
}

/* Put sensor into sleep mode */
static void mpu6050_sleep(void *arg)
{
    struct i2c_client *client = arg;

    if (i2c_smbus_write_byte_data(
            client, MPU6050_PWR_MGMT_1, 0x40) < 0)
        dev_warn(&client->dev,
                 "Failed to enter sleep mode\n");
}

/* Define IIO channels */
#define MPU6050_CHANNEL(_type, _axis, _addr) { \
    .type = (_type), \
    .modified = 1, \
    .channel2 = IIO_MOD_##_axis, \
    .address = (_addr), \
    .info_mask_separate = BIT(IIO_CHAN_INFO_RAW), \
    .info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE), \
    .scan_index = -1, \
}

/* Six-axis channel table */
static const struct iio_chan_spec mpu6050_channels[] = {
    MPU6050_CHANNEL(IIO_ACCEL, X,
                    MPU6050_ACCEL_XOUT_H),
    MPU6050_CHANNEL(IIO_ACCEL, Y,
                    MPU6050_ACCEL_YOUT_H),
    MPU6050_CHANNEL(IIO_ACCEL, Z,
                    MPU6050_ACCEL_ZOUT_H),

    MPU6050_CHANNEL(IIO_ANGL_VEL, X,
                    MPU6050_GYRO_XOUT_H),
    MPU6050_CHANNEL(IIO_ANGL_VEL, Y,
                    MPU6050_GYRO_YOUT_H),
    MPU6050_CHANNEL(IIO_ANGL_VEL, Z,
                    MPU6050_GYRO_ZOUT_H),
};

/* IIO read callback */
static int mpu6050_read_raw(
    struct iio_dev *indio_dev,
    const struct iio_chan_spec *chan,
    int *val, int *val2, long mask)
{
    struct mpu6050_data *data = iio_priv(indio_dev);
    int ret;

    switch (mask) {

    case IIO_CHAN_INFO_RAW:

        mutex_lock(&data->lock);

        ret = i2c_smbus_read_word_swapped(
            data->client, chan->address);

        mutex_unlock(&data->lock);

        if (ret < 0)
            return ret;

        *val = (s16)ret;

        return IIO_VAL_INT;

    case IIO_CHAN_INFO_SCALE:

        switch (chan->type) {

        case IIO_ACCEL:
            /* 9.80665 / 16384 m/s^2 per LSB */
            *val = 0;
            *val2 = 598550;
            return IIO_VAL_INT_PLUS_NANO;

        case IIO_ANGL_VEL:
            /* pi / (180 * 65.5) rad/s per LSB */
            *val = 0;
            *val2 = 266462;
            return IIO_VAL_INT_PLUS_NANO;

        default:
            return -EINVAL;
        }

    default:
        return -EINVAL;
    }
}

/* IIO operations */
static const struct iio_info mpu6050_info = {
    .read_raw = mpu6050_read_raw,
};

/* Probe function */
static int mpu6050_probe(struct i2c_client *client)
{
    struct iio_dev *indio_dev;
    struct mpu6050_data *data;
    int ret;

    dev_info(&client->dev,
             "MPU6050 V3 IIO probe started\n");

    /* Check I2C adapter capabilities */
    if (!i2c_check_functionality(client->adapter,
            I2C_FUNC_SMBUS_BYTE_DATA |
            I2C_FUNC_SMBUS_READ_WORD_DATA))
        return -EOPNOTSUPP;

    /* Verify chip identity */
    ret = i2c_smbus_read_byte_data(
        client, MPU6050_WHO_AM_I);

    if (ret < 0)
        return ret;

    dev_info(&client->dev,
             "WHO_AM_I = 0x%02x\n", ret);

    if (ret != MPU6050_ID)
        return -ENODEV;

    /* Allocate IIO device */
    indio_dev = devm_iio_device_alloc(
        &client->dev, sizeof(*data));

    if (!indio_dev)
        return -ENOMEM;

    data = iio_priv(indio_dev);
    data->client = client;

    mutex_init(&data->lock);

    i2c_set_clientdata(client, indio_dev);

    /* Register sensor cleanup */
    ret = devm_add_action_or_reset(
        &client->dev, mpu6050_sleep, client);

    if (ret)
        return ret;

    /* Initialize sensor */
    ret = mpu6050_init_sensor(client);

    if (ret < 0)
        return ret;

    /* Configure IIO device */
    indio_dev->name = "my_mpu6050";
    indio_dev->info = &mpu6050_info;
    indio_dev->modes = INDIO_DIRECT_MODE;
    indio_dev->channels = mpu6050_channels;
    indio_dev->num_channels =
        ARRAY_SIZE(mpu6050_channels);

    /* Register IIO device */
    ret = devm_iio_device_register(
        &client->dev, indio_dev);

    if (ret < 0) {
        dev_err(&client->dev,
                "IIO registration failed: %d\n", ret);
        return ret;
    }

    dev_info(&client->dev,
             "MPU6050 IIO device registered successfully\n");

    return 0;
}

/* Remove function */
static void mpu6050_remove(struct i2c_client *client)
{
    dev_info(&client->dev,
             "MPU6050 V3 IIO driver removed\n");
}

/* I2C device ID table */
static const struct i2c_device_id mpu6050_id[] = {
    { "my_mpu6050", 0 },
    { }
};

MODULE_DEVICE_TABLE(i2c, mpu6050_id);

/* I2C driver registration */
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
MODULE_DESCRIPTION("MPU6050 Linux IIO Six-Axis Driver V3");
MODULE_VERSION("3.0");
