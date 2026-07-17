#ifndef __ADXL362_H__
#define __ADXL362_H__

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"

/* ========================================================================== */
/* ADXL362 REGISTERS                             */
/* ========================================================================== */
#define ADXL362_WRITE_REG 0x0A
#define ADXL362_READ_REG 0x0B
#define ADXL362_WRITE_FIFO 0x0D

#define ADXL362_REG_DEVID_AD 0x00
#define ADXL362_REG_DEVID_MST 0x01
#define ADXL362_REG_PARTID 0x02
#define ADXL362_REG_REVID 0x03
#define ADXL362_REG_XDATA 0x08
#define ADXL362_REG_YDATA 0x09
#define ADXL362_REG_ZDATA 0x0A
#define ADXL362_REG_STATUS 0x0B
#define ADXL362_REG_FIFO_L 0x0C
#define ADXL362_REG_FIFO_H 0x0D
#define ADXL362_REG_XDATA_L 0x0E
#define ADXL362_REG_XDATA_H 0x0F
#define ADXL362_REG_YDATA_L 0x10
#define ADXL362_REG_YDATA_H 0x11
#define ADXL362_REG_ZDATA_L 0x12
#define ADXL362_REG_ZDATA_H 0x13
#define ADXL362_REG_TEMP_L 0x14
#define ADXL362_REG_TEMP_H 0x15
#define ADXL362_REG_SOFT_RESET 0x1F
#define ADXL362_REG_THRESH_ACT_L 0x20
#define ADXL362_REG_THRESH_ACT_H 0x21
#define ADXL362_REG_TIME_ACT 0x22
#define ADXL362_REG_THRESH_INACT_L 0x23
#define ADXL362_REG_THRESH_INACT_H 0x24
#define ADXL362_REG_TIME_INACT_L 0x25
#define ADXL362_REG_TIME_INACT_H 0x26
#define ADXL362_REG_ACT_INACT_CTL 0x27
#define ADXL362_REG_FIFO_CTL 0x28
#define ADXL362_REG_FIFO_SAMPLES 0x29
#define ADXL362_REG_INTMAP1 0x2A
#define ADXL362_REG_INTMAP2 0x2B
#define ADXL362_REG_FILTER_CTL 0x2C
#define ADXL362_REG_POWER_CTL 0x2D
#define ADXL362_REG_SELF_TEST 0x2E

/* ADXL362_REG_STATUS definitions */
#define ADXL362_STATUS_ERR_USER_REGS (1 << 7)
#define ADXL362_STATUS_AWAKE (1 << 6)
#define ADXL362_STATUS_INACT (1 << 5)
#define ADXL362_STATUS_ACT (1 << 4)
#define ADXL362_STATUS_FIFO_OVERRUN (1 << 3)
#define ADXL362_STATUS_FIFO_WATERMARK (1 << 2)
#define ADXL362_STATUS_FIFO_RDY (1 << 1)
#define ADXL362_STATUS_DATA_RDY (1 << 0)

/* ADXL362_REG_ACT_INACT_CTL definitions */
#define ADXL362_ACT_INACT_CTL_LINKLOOP(x) (((x) & 0x3) << 4)
#define ADXL362_ACT_INACT_CTL_INACT_REF (1 << 3)
#define ADXL362_ACT_INACT_CTL_INACT_EN (1 << 2)
#define ADXL362_ACT_INACT_CTL_ACT_REF (1 << 1)
#define ADXL362_ACT_INACT_CTL_ACT_EN (1 << 0)

/* ADXL362_REG_FIFO_CTL */
#define ADXL362_FIFO_CTL_AH (1 << 3)
#define ADXL362_FIFO_CTL_FIFO_TEMP (1 << 2)
#define ADXL362_FIFO_CTL_FIFO_MODE(x) (((x) & 0x3) << 0)

/* ADXL362_FIFO_CTL_FIFO_MODE(x) options */
#define ADXL362_FIFO_DISABLE 0
#define ADXL362_FIFO_OLDEST_SAVED 1
#define ADXL362_FIFO_STREAM 2
#define ADXL362_FIFO_TRIGGERED 3

/* ADXL362_REG_INTMAP1 & 2 */
#define ADXL362_INTMAP_INT_LOW (1 << 7)
#define ADXL362_INTMAP_AWAKE (1 << 6)
#define ADXL362_INTMAP_INACT (1 << 5)
#define ADXL362_INTMAP_ACT (1 << 4)
#define ADXL362_INTMAP_FIFO_OVERRUN (1 << 3)
#define ADXL362_INTMAP_FIFO_WATERMARK (1 << 2)
#define ADXL362_INTMAP_FIFO_READY (1 << 1)
#define ADXL362_INTMAP_DATA_READY (1 << 0)

/* ADXL362_REG_FILTER_CTL definitions */
#define ADXL362_FILTER_CTL_RANGE(x) (((x) & 0x3) << 6)
#define ADXL362_FILTER_CTL_RES (1 << 5)
#define ADXL362_FILTER_CTL_HALF_BW (1 << 4)
#define ADXL362_FILTER_CTL_EXT_SAMPLE (1 << 3)
#define ADXL362_FILTER_CTL_ODR(x) (((x) & 0x7) << 0)

#define ADXL362_RANGE_2G 0
#define ADXL362_RANGE_4G 1
#define ADXL362_RANGE_8G 2

#define ADXL362_ODR_12_5_HZ 0
#define ADXL362_ODR_25_HZ 1
#define ADXL362_ODR_50_HZ 2
#define ADXL362_ODR_100_HZ 3
#define ADXL362_ODR_200_HZ 4
#define ADXL362_ODR_400_HZ 5

/* ADXL362_REG_POWER_CTL definitions */
#define ADXL362_POWER_CTL_RES (1 << 7)
#define ADXL362_POWER_CTL_EXT_CLK (1 << 6)
#define ADXL362_POWER_CTL_LOW_NOISE(x) (((x) & 0x3) << 4)
#define ADXL362_POWER_CTL_WAKEUP (1 << 3)
#define ADXL362_POWER_CTL_AUTOSLEEP (1 << 2)
#define ADXL362_POWER_CTL_MEASURE(x) (((x) & 0x3) << 0)

#define ADXL362_MEASURE_STANDBY 0
#define ADXL362_MEASURE_ON 2

#define ADXL362_DEVICE_AD 0xAD
#define ADXL362_DEVICE_MST 0x1D
#define ADXL362_PART_ID 0xF2
#define ADXL362_RESET_KEY 0x52

#define ADXL362_SPI_SPEED_HZ 5000000

    /* ========================================================================== */
    /* HANDLE STRUCT                                */
    /* ========================================================================== */
    typedef struct
    {
        spi_device_handle_t spi_handle;
        gpio_num_t cs_pin;
        uint8_t selectedRange; // Cache lưu dải đo hiện tại (2, 4, 8)
        float gx, gy, gz;      // Cache lưu giá trị gia tốc ra g
    } ADXL362_Handle_t;

    /* ========================================================================== */
    /* FUNCTION PROTOTYPES                            */
    /* ========================================================================== */
    esp_err_t ADXL362_Init(ADXL362_Handle_t *handle, gpio_num_t cs_pin);
    bool ADXL362_Check(ADXL362_Handle_t *handle);

    void ADXL362_SetRegisterValue(ADXL362_Handle_t *handle, uint16_t registerValue, unsigned char registerAddress, unsigned char bytesNumber);
    void ADXL362_GetRegisterValue(ADXL362_Handle_t *handle, unsigned char *pReadData, unsigned char registerAddress, unsigned char bytesNumber);

    void ADXL362_SoftwareReset(ADXL362_Handle_t *handle);
    void ADXL362_SetPowerMode(ADXL362_Handle_t *handle, unsigned char pwrMode);
    void ADXL362_SetMeasurementMode(ADXL362_Handle_t *handle);
    void ADXL362_SetStandbyMode(ADXL362_Handle_t *handle);
    void ADXL362_SetWakeupMode(ADXL362_Handle_t *handle, bool wakeup);
    void ADXL362_SetRange(ADXL362_Handle_t *handle, unsigned char gRange);
    void ADXL362_SetOutputRate(ADXL362_Handle_t *handle, unsigned char outRate);

    void ADXL362_GetXyz(ADXL362_Handle_t *handle, int16_t *x, int16_t *y, int16_t *z);
    void ADXL362_GetGxyz(ADXL362_Handle_t *handle, float *x, float *y, float *z);
    float ADXL362_ReadTemperature(ADXL362_Handle_t *handle);

    void ADXL362_FifoSetup(ADXL362_Handle_t *handle, unsigned char mode, unsigned short waterMarkLvl, unsigned char enTempRead);
    void ADXL362_SetupActivityDetection(ADXL362_Handle_t *handle, unsigned char refOrAbs, unsigned short threshold, unsigned char time);
    void ADXL362_SetupInactivityDetection(ADXL362_Handle_t *handle, unsigned char refOrAbs, unsigned short threshold, unsigned short time);
    void ADXL362_SetIntMap1(ADXL362_Handle_t *handle, unsigned char awakeMap);
    void ADXL362_SetIntMap2(ADXL362_Handle_t *handle, unsigned char awakeMap);

    esp_err_t ADXL362_Start(ADXL362_Handle_t *handle);
    bool ADXL362_Update(ADXL362_Handle_t *handle);
    float ADXL362_GetMag(ADXL362_Handle_t *handle);

    /* ========================================================================== */
    /* CÁC HÀM ĐỌC FIFO                                                           */
    /* ========================================================================== */
    uint16_t ADXL362_GetFifoEntriesCount(ADXL362_Handle_t *handle);
    void ADXL362_ReadFifo(ADXL362_Handle_t *handle, uint16_t num_entries, int16_t *x_buf, int16_t *y_buf, int16_t *z_buf, uint16_t *sets_read);

#ifdef __cplusplus
}
#endif

#endif /* __ADXL362_H__ */