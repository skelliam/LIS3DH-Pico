#ifndef LIS3DH_HPP
#define LIS3DH_HPP

#include "hardware/i2c.h"
#include "pico/stdlib.h"

#define LIS3DH_ADDR (0x18)

#define LIS3DH_REG_TEMP_CFG (0x1F)
#define LIS3DH_REG_CTRL_1 (0x20)
#define LIS3DH_REG_CTRL_2 (0x21)
#define LIS3DH_REG_CTRL_3 (0x22)
#define LIS3DH_REG_CTRL_4 (0x23)
#define LIS3DH_REG_CTRL_5 (0x24)
#define LIS3DH_REG_CTRL_6 (0x25)
#define LIS3DH_REG_REFERENCE (0x26)
#define LIS3DH_REG_STATUS (0x27)
#define LIS3DH_REG_OUT_X_L (0x28)
#define LIS3DH_REG_OUT_Y_L (0x2A)
#define LIS3DH_REG_OUT_Z_L (0x2C)

#define LIS3DH_REG_WHO_AM_I (0x0F)
#define LI3DH_WHO_AM_I (0x33)

#define LIS3DH_BYTE_TIMEOUT_US (1000)

#define LIS3DH_CTRLREG1_POWERDOWN 0x00
#define LIS3DH_CTRLREG1_NORMAL_1HZ 0x10  //normal and lowpower modes both this frequency
#define LIS3DH_CTRLREG1_NORMAL_10HZ 0x20
#define LIS3DH_CTRLREG1_NORMAL_25HZ 0x30
#define LIS3DH_CTRLREG1_NORMAL_50HZ 0x40
#define LIS3DH_CTRLREG1_NORMAL_100HZ 0x50
#define LIS3DH_CTRLREG1_NORMAL_200HZ 0x60
#define LIS3DH_CTRLREG1_NORMAL_400HZ 0x70
#define LIS3DH_CTRLREG1_LOWPOWER_1600HZ 0x80
#define LIS3DH_CTRLREG1_NORMAL_1250HZ_LOWPOWER_5000HZ 0x90

#define LIS3DH_CTRLREG1_LOWPOWER_ENABLE 0x08
#define LIS3DH_CTRLREG1_ZAXIS_ENABLE 0x04
#define LIS3DH_CTRLREG1_YAXIS_ENABLE 0x02
#define LIS3DH_CTRLREG1_XAXIS_ENABLE 0x01

#define LIS3DH_CTRLREG4_FULLSCALE_RES_2G 0x00 //default
#define LIS3DH_CTRLREG4_FULLSCALE_RES_4G 0x10
#define LIS3DH_CTRLREG4_FULLSCALE_RES_8G 0x20
#define LIS3DH_CTRLREG4_FULLSCALE_RES_16G 0x30
#define LIS3DH_CTRLREG4_BLOCK_DATA_UPDATE_ENABLE 0x80
#define LIS3DH_CTRLREG4_LITTLE_ENDIAN_ENABLE 0x40 
#define LIS3DH_CTRLREG4_HIGHRES_ENABLE 0x08
#define LIS3DH_CTRLREG4_SELFTEST_TEST0_ENABLE 0x02
#define LIS3DH_CTRLREG4_SELFTEST_TEST1_ENABLE 0x04

#define LIS3DH_STATUSREG_ZYXAXIS_OVERRUN 0x80
#define LIS3DH_STATUSREG_ZAXIS_OVERRUN 0x40
#define LIS3DH_STATUSREG_YAXIS_OVERRUN 0x20
#define LIS3DH_STATUSREG_XAXIS_OVERRUN 0x10
#define LIS3DH_STATUSREG_ZYXAXIS_NEWDATA_AVAIL 0x08
#define LIS3DH_STATUSREG_ZAXIS_NEWDATA_AVAIL 0x04
#define LIS3DH_STATUSREG_YAXIS_NEWDATA_AVAIL 0x02
#define LIS3DH_STATUSREG_XAXIS_NEWDATA_AVAIL 0x01

/**
 * Representation of the LIS3DH sensor
 */
class LIS3DH {
public:
    /**
     * Initializes an LIS3DH object on an I2C bus.
     * @param i2c_type The I2C bus that this sensor is on
     */
    LIS3DH(i2c_inst_t *i2c_type);

    /**
     * Attempts to establish a connection with the sensor and initiates a software reset.
     * @param configuration of control registers 1-4; default value is X,Y,Z axis enabled, 16g resolution, 1250Hz data rate in normal mode, 5000Hz data rate in low power mode
     *        
     * @return True on successful connection, false otherwise
     */
    bool begin(uint32_t reg1234_config = ((LIS3DH_CTRLREG1_NORMAL_1250HZ_LOWPOWER_5000HZ | LIS3DH_CTRLREG1_ZAXIS_ENABLE | LIS3DH_CTRLREG1_YAXIS_ENABLE | LIS3DH_CTRLREG1_XAXIS_ENABLE) << 24) | LIS3DH_CTRLREG4_FULLSCALE_RES_16G);

    /**
     * Reads 3-axis acceleration values in G's.
     * @param x The resulting x-axis acceleration
     * @param y The resulting y-axis acceleration
     * @param z The resulting z-axis acceleration
     * @return True on successful read, false otherwise
     */
    bool read_accel(float *x, float *y, float *z);

private:
    /**
     * Reads the LIS3DH's electronic ID.
     * @return The resulting electronic ID
     */
    uint8_t get_id();

    /**
     * Writes to a register.
     * @param reg The address of the register to write to
     * @param val The byte of data to write
     * @return True on successful write, false otherwise
     */
    bool write_register(const uint8_t reg, const uint8_t val);

    /**
     * The scaling factor for acceleration values.
     * This is dependent on the full-scale range.
     */
    int lsb = 48;

    /**
     * The I2C bus
     */
    i2c_inst_t *i2c;
};

#endif // LIS3DH_HPP