#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/i2c.h>

#define MPU6050_WHO_AM_I  0x75
#define MPU6050_ID        0x68

/* Called when the device matches the driver */
static int mpu6050_probe(struct i2c_client *client)
{
    int ret;

    dev_info(&client->dev, "MPU6050 probe started\n");

    /* Read WHO_AM_I register */
    ret = i2c_smbus_read_byte_data(client, MPU6050_WHO_AM_I);

    if (ret < 0) {
        dev_err(&client->dev, "Failed to read WHO_AM_I\n");
        return ret;
    }

    dev_info(&client->dev, "WHO_AM_I = 0x%02x\n", ret);

    /* Verify device identity */
    if (ret != MPU6050_ID) {
        dev_err(&client->dev, "Invalid device ID\n");
        return -ENODEV;
    }

    dev_info(&client->dev,
             "MPU6050 detected successfully!\n");

    return 0;
}

/* Called when the device is removed */
static void mpu6050_remove(struct i2c_client *client)
{
    dev_info(&client->dev, "MPU6050 driver removed\n");
}

/* I2C device ID table */
static const struct i2c_device_id mpu6050_id[] = {
    { "my_mpu6050", 0 },
    { }
};

MODULE_DEVICE_TABLE(i2c, mpu6050_id);

/* I2C driver structure */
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
MODULE_DESCRIPTION("MPU6050 I2C Driver V1");
MODULE_VERSION("1.0");
