#include "ADXL362.h"
#include <string.h>

static const char *TAG = "ADXL362";

/* ========================================================================== */
/* CẤU TRÚC ĐỌC/GHI SPI CHUẨN ESP-IDF                    */
/* ========================================================================== */
void ADXL362_SetRegisterValue(ADXL362_Handle_t *handle, unsigned short registerValue, unsigned char registerAddress, unsigned char bytesNumber)
{
    // Bắt buộc dùng static để bảo vệ vùng nhớ DMA không bị thả nổi
    static uint8_t tx_buf[4];
    memset(tx_buf, 0, sizeof(tx_buf));

    tx_buf[0] = ADXL362_WRITE_REG;
    tx_buf[1] = registerAddress;
    tx_buf[2] = (registerValue & 0x00FF);
    if (bytesNumber > 1)
    {
        tx_buf[3] = (registerValue >> 8);
    }

    spi_transaction_t trans = {
        .length = (2 + bytesNumber) * 8,
        .tx_buffer = tx_buf,
    };

    // Khóa Bus để chống xung đột với ngắt MAX30003
    spi_device_acquire_bus(handle->spi_handle, portMAX_DELAY);
    gpio_set_level(handle->cs_pin, 0);
    spi_device_transmit(handle->spi_handle, &trans);
    gpio_set_level(handle->cs_pin, 1);
    spi_device_release_bus(handle->spi_handle);
}

void ADXL362_GetRegisterValue(ADXL362_Handle_t *handle, unsigned char *pReadData, unsigned char registerAddress, unsigned char bytesNumber)
{
    // Bắt buộc dùng static
    static uint8_t tx_buf[32];
    static uint8_t rx_buf[32];
    memset(tx_buf, 0, sizeof(tx_buf));
    memset(rx_buf, 0, sizeof(rx_buf));

    tx_buf[0] = ADXL362_READ_REG;
    tx_buf[1] = registerAddress;

    spi_transaction_t trans = {
        .length = (2 + bytesNumber) * 8,
        .tx_buffer = tx_buf,
        .rx_buffer = rx_buf,
    };

    spi_device_acquire_bus(handle->spi_handle, portMAX_DELAY);
    gpio_set_level(handle->cs_pin, 0);
    spi_device_transmit(handle->spi_handle, &trans);
    gpio_set_level(handle->cs_pin, 1);
    spi_device_release_bus(handle->spi_handle);

    // Lấy data chuẩn sau byte lệnh (2 byte đầu là rác của lúc phát lệnh)
    memcpy(pReadData, &rx_buf[2], bytesNumber);
}

/* ========================================================================== */
/* CÁC HÀM CẤU HÌNH LÕI                           */
/* ========================================================================== */

bool ADXL362_Check(ADXL362_Handle_t *handle)
{
    unsigned char regValue = 0;

    ADXL362_GetRegisterValue(handle, &regValue, ADXL362_REG_DEVID_AD, 1);
    if (regValue != ADXL362_DEVICE_AD)
        return false;

    ADXL362_GetRegisterValue(handle, &regValue, ADXL362_REG_DEVID_MST, 1);
    if (regValue != ADXL362_DEVICE_MST)
        return false;

    ADXL362_GetRegisterValue(handle, &regValue, ADXL362_REG_PARTID, 1);
    if (regValue != ADXL362_PART_ID)
        return false;

    return true;
}

void ADXL362_SoftwareReset(ADXL362_Handle_t *handle)
{
    ADXL362_SetRegisterValue(handle, ADXL362_RESET_KEY, ADXL362_REG_SOFT_RESET, 1);
}

esp_err_t ADXL362_Init(ADXL362_Handle_t *handle, gpio_num_t cs_pin)
{
    handle->cs_pin = cs_pin;

    /* Cấu hình chân CS */
    gpio_config_t cs_cfg = {
        .pin_bit_mask = (1ULL << cs_pin),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&cs_cfg);
    gpio_set_level(cs_pin, 1);

    /* Gắn ADXL362 vào SPI Bus chung (SPI2_HOST) */
    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = ADXL362_SPI_SPEED_HZ,
        .mode = 0,
        .spics_io_num = -1, // CS tự quản lý
        .queue_size = 1,
    };

    esp_err_t err = spi_bus_add_device(SPI2_HOST, &dev_cfg, &handle->spi_handle);
    if (err != ESP_OK)
        return err;

    /* Reset & Check */
    ADXL362_SoftwareReset(handle);
    vTaskDelay(pdMS_TO_TICKS(20));

    if (ADXL362_Check(handle) == false)
    {
        ESP_LOGE(TAG, "Khong tim thay IC ADXL362!");
        return ESP_FAIL;
    }

    handle->selectedRange = 2; // Mặc định reset là 2g
    ESP_LOGI(TAG, "Khoi tao ADXL362 thanh cong tren SPI");
    return ESP_OK;
}

void ADXL362_SetPowerMode(ADXL362_Handle_t *handle, unsigned char pwrMode)
{
    unsigned char oldPowerCtl = 0;
    unsigned char newPowerCtl = 0;

    ADXL362_GetRegisterValue(handle, &oldPowerCtl, ADXL362_REG_POWER_CTL, 1);
    newPowerCtl = oldPowerCtl & ~ADXL362_POWER_CTL_MEASURE(0x3);
    newPowerCtl = newPowerCtl | (pwrMode * ADXL362_POWER_CTL_MEASURE(ADXL362_MEASURE_ON));
    ADXL362_SetRegisterValue(handle, newPowerCtl, ADXL362_REG_POWER_CTL, 1);
}

void ADXL362_SetMeasurementMode(ADXL362_Handle_t *handle) { ADXL362_SetPowerMode(handle, 1); }
void ADXL362_SetStandbyMode(ADXL362_Handle_t *handle) { ADXL362_SetPowerMode(handle, 0); }

void ADXL362_SetWakeupMode(ADXL362_Handle_t *handle, bool wakeup)
{
    unsigned char oldPowerCtl = 0;
    unsigned char newPowerCtl = 0;

    ADXL362_GetRegisterValue(handle, &oldPowerCtl, ADXL362_REG_POWER_CTL, 1);
    newPowerCtl = oldPowerCtl & ~ADXL362_POWER_CTL_MEASURE(0x8);
    if (wakeup)
        newPowerCtl = newPowerCtl | ADXL362_POWER_CTL_WAKEUP;
    ADXL362_SetRegisterValue(handle, newPowerCtl, ADXL362_REG_POWER_CTL, 1);
}

void ADXL362_SetRange(ADXL362_Handle_t *handle, unsigned char gRange)
{
    unsigned char oldFilterCtl = 0;
    unsigned char newFilterCtl = 0;

    ADXL362_GetRegisterValue(handle, &oldFilterCtl, ADXL362_REG_FILTER_CTL, 1);
    newFilterCtl = oldFilterCtl & ~ADXL362_FILTER_CTL_RANGE(0x3);
    newFilterCtl = newFilterCtl | ADXL362_FILTER_CTL_RANGE(gRange);
    ADXL362_SetRegisterValue(handle, newFilterCtl, ADXL362_REG_FILTER_CTL, 1);
    handle->selectedRange = (1 << gRange) * 2; // Cập nhật cache Range
}

void ADXL362_SetOutputRate(ADXL362_Handle_t *handle, unsigned char outRate)
{
    unsigned char oldFilterCtl = 0;
    unsigned char newFilterCtl = 0;

    ADXL362_GetRegisterValue(handle, &oldFilterCtl, ADXL362_REG_FILTER_CTL, 1);
    newFilterCtl = oldFilterCtl & ~ADXL362_FILTER_CTL_ODR(0x7);
    newFilterCtl = newFilterCtl | ADXL362_FILTER_CTL_ODR(outRate);
    ADXL362_SetRegisterValue(handle, newFilterCtl, ADXL362_REG_FILTER_CTL, 1);
}

/* ========================================================================== */
/* CÁC HÀM LẤY DATA                             */
/* ========================================================================== */

void ADXL362_GetXyz(ADXL362_Handle_t *handle, int16_t *x, int16_t *y, int16_t *z)
{
    unsigned char xyzValues[6] = {0};
    ADXL362_GetRegisterValue(handle, xyzValues, ADXL362_REG_XDATA_L, 6);

    *x = (int16_t)((xyzValues[1] << 8) | xyzValues[0]);
    *y = (int16_t)((xyzValues[3] << 8) | xyzValues[2]);
    *z = (int16_t)((xyzValues[5] << 8) | xyzValues[4]);
}

void ADXL362_GetGxyz(ADXL362_Handle_t *handle, float *x, float *y, float *z)
{
    int16_t raw_x, raw_y, raw_z;
    ADXL362_GetXyz(handle, &raw_x, &raw_y, &raw_z);

    // Tính hệ số chia chuẩn theo dải phân giải (VD: 2G -> Scale 1000)
    float scale = 1000.0f / (handle->selectedRange / 2.0f);
    *x = (float)raw_x / scale;
    *y = (float)raw_y / scale;
    *z = (float)raw_z / scale;
}

float ADXL362_ReadTemperature(ADXL362_Handle_t *handle)
{
    unsigned char rawTempData[2] = {0};
    ADXL362_GetRegisterValue(handle, rawTempData, ADXL362_REG_TEMP_L, 2);
    int16_t signedTemp = (int16_t)((rawTempData[1] << 8) | rawTempData[0]);
    return (float)signedTemp * 0.065f;
}

/* ========================================================================== */
/* CÁC HÀM CHỨC NĂNG NÂNG CAO                     */
/* ========================================================================== */

void ADXL362_FifoSetup(ADXL362_Handle_t *handle, unsigned char mode, unsigned short waterMarkLvl, unsigned char enTempRead)
{
    unsigned char writeVal = ADXL362_FIFO_CTL_FIFO_MODE(mode) | (enTempRead * ADXL362_FIFO_CTL_FIFO_TEMP) | ADXL362_FIFO_CTL_AH;
    ADXL362_SetRegisterValue(handle, writeVal, ADXL362_REG_FIFO_CTL, 1);
    ADXL362_SetRegisterValue(handle, waterMarkLvl & 0xFF, ADXL362_REG_FIFO_SAMPLES, 1);
}

void ADXL362_SetupActivityDetection(ADXL362_Handle_t *handle, unsigned char refOrAbs, unsigned short threshold, unsigned char time)
{
    unsigned char oldActInactReg = 0, newActInactReg = 0;
    ADXL362_SetRegisterValue(handle, (threshold & 0x7FF), ADXL362_REG_THRESH_ACT_L, 2);
    ADXL362_SetRegisterValue(handle, time, ADXL362_REG_TIME_ACT, 1);

    ADXL362_GetRegisterValue(handle, &oldActInactReg, ADXL362_REG_ACT_INACT_CTL, 1);
    newActInactReg = oldActInactReg & ~ADXL362_ACT_INACT_CTL_ACT_REF;
    newActInactReg |= ADXL362_ACT_INACT_CTL_ACT_EN | (refOrAbs * ADXL362_ACT_INACT_CTL_ACT_REF);
    ADXL362_SetRegisterValue(handle, newActInactReg, ADXL362_REG_ACT_INACT_CTL, 1);
}

void ADXL362_SetupInactivityDetection(ADXL362_Handle_t *handle, unsigned char refOrAbs, unsigned short threshold, unsigned short time)
{
    unsigned char oldActInactReg = 0, newActInactReg = 0;
    ADXL362_SetRegisterValue(handle, (threshold & 0x7FF), ADXL362_REG_THRESH_INACT_L, 2);
    ADXL362_SetRegisterValue(handle, time, ADXL362_REG_TIME_INACT_L, 2);

    ADXL362_GetRegisterValue(handle, &oldActInactReg, ADXL362_REG_ACT_INACT_CTL, 1);
    newActInactReg = oldActInactReg & ~ADXL362_ACT_INACT_CTL_INACT_REF;
    newActInactReg |= ADXL362_ACT_INACT_CTL_INACT_EN | (refOrAbs * ADXL362_ACT_INACT_CTL_INACT_REF);
    ADXL362_SetRegisterValue(handle, newActInactReg, ADXL362_REG_ACT_INACT_CTL, 1);
}

void ADXL362_SetIntMap1(ADXL362_Handle_t *handle, unsigned char awakeMap) { ADXL362_SetRegisterValue(handle, awakeMap, ADXL362_REG_INTMAP1, 1); }
void ADXL362_SetIntMap2(ADXL362_Handle_t *handle, unsigned char awakeMap) { ADXL362_SetRegisterValue(handle, awakeMap, ADXL362_REG_INTMAP2, 1); }

/* ========================================================================== */
/* WRAPPER TƯƠNG THÍCH VỚI DỰ ÁN ECG                   */
/* ========================================================================== */

// esp_err_t ADXL362_Start(ADXL362_Handle_t *handle)
// {
//     ADXL362_SetRange(handle, ADXL362_RANGE_4G);        // Đặt dải +-4g cho té ngã
//     ADXL362_SetOutputRate(handle, ADXL362_ODR_100_HZ); // Đặt tốc độ lấy mẫu 100Hz
//     ADXL362_SetMeasurementMode(handle);                // Bật cảm biến
//     return ESP_OK;
// }

esp_err_t ADXL362_Start(ADXL362_Handle_t *handle)
{
    ADXL362_SetRange(handle, ADXL362_RANGE_4G);        // Đặt dải đo +-4G
    ADXL362_SetOutputRate(handle, ADXL362_ODR_100_HZ); // Tốc độ lấy mẫu 100Hz

    // Tắt chế độ FIFO (Bypass)
    ADXL362_SetRegisterValue(handle, 0x00, ADXL362_REG_FIFO_CTL, 1);

    // Ánh xạ ngắt Data Ready (Bit 0) ra chân INT1
    ADXL362_SetIntMap1(handle, ADXL362_INTMAP_DATA_READY); // = 0x01

    ADXL362_SetMeasurementMode(handle); // Bật cảm biến
    return ESP_OK;
}

bool ADXL362_Update(ADXL362_Handle_t *handle)
{
    // Đọc ra G và lưu thẳng vào cache struct
    ADXL362_GetGxyz(handle, &handle->gx, &handle->gy, &handle->gz);
    return true; // Luôn trả true vì SPI đồng bộ
}

float ADXL362_GetMag(ADXL362_Handle_t *handle)
{
    // Trả về Vector tổng hợp (công thức Pitago)
    return sqrtf(handle->gx * handle->gx + handle->gy * handle->gy + handle->gz * handle->gz);
}

/* ========================================================================== */
/* CÁC HÀM ĐỌC DỮ LIỆU TỪ FIFO                                                */
/* ========================================================================== */

// Hàm kiểm tra xem trong FIFO đang có bao nhiêu phần tử (entries)
uint16_t ADXL362_GetFifoEntriesCount(ADXL362_Handle_t *handle)
{
    unsigned char entries[2] = {0};
    // Đọc 2 thanh ghi ADXL362_REG_FIFO_L (0x0C) và ADXL362_REG_FIFO_H (0x0D)
    ADXL362_GetRegisterValue(handle, entries, ADXL362_REG_FIFO_L, 2);

    // Ghép 2 byte lại (số lượng max là 512 entries)
    return (uint16_t)((entries[1] << 8) | entries[0]);
}

// Hàm đọc toàn bộ (Burst Read) dữ liệu FIFO và tách ra mảng X, Y, Z
// Lưu ý: num_entries là số mẫu cần đọc. Mảng x_buf, y_buf, z_buf phải đủ sức chứa.
void ADXL362_ReadFifo(ADXL362_Handle_t *handle, uint16_t num_entries, int16_t *x_buf, int16_t *y_buf, int16_t *z_buf, uint16_t *sets_read)
{
    if (num_entries == 0)
    {
        *sets_read = 0;
        return;
    }

    size_t total_data_bytes = num_entries * 2;
    uint8_t *tx_buf = calloc(total_data_bytes + 1, sizeof(uint8_t));
    uint8_t *rx_buf = calloc(total_data_bytes + 1, sizeof(uint8_t));
    if (!tx_buf || !rx_buf)
    {
        ESP_LOGE("ADXL362", "Loi cap phat bo nho doc FIFO!");
        if (tx_buf)
            free(tx_buf);
        if (rx_buf)
            free(rx_buf);
        *sets_read = 0;
        return;
    }

    tx_buf[0] = ADXL362_WRITE_FIFO; // Lệnh 0x0D

    spi_transaction_t trans = {
        .length = (total_data_bytes + 1) * 8,
        .tx_buffer = tx_buf,
        .rx_buffer = rx_buf,
    };

    spi_device_acquire_bus(handle->spi_handle, portMAX_DELAY);
    gpio_set_level(handle->cs_pin, 0);
    spi_device_transmit(handle->spi_handle, &trans);
    gpio_set_level(handle->cs_pin, 1);
    spi_device_release_bus(handle->spi_handle);

    *sets_read = 0;
    int16_t *current_buf = NULL; // con trỏ đến buffer hiện tại (X, Y, Z)
    uint8_t channel_idx = 0;     // 0 = chờ X, 1 = chờ Y, 2 = chờ Z

    for (int i = 0; i < total_data_bytes; i += 2)
    {
        uint8_t byteL = rx_buf[1 + i];
        uint8_t byteH = rx_buf[1 + i + 1];
        uint16_t raw_val = (byteH << 8) | byteL;

        // Trích xuất loại kênh (2 bit cao nhất)
        uint8_t dataType = (raw_val >> 14) & 0x03;

        // Chuyển đổi sang giá trị gia tốc 12‑bit có dấu đúng chuẩn
        int16_t value = (int16_t)(raw_val << 4) >> 4; // sign‑extend từ bit 11

        // Phân phối vào đúng buffer
        if (dataType == 0)
        { // X
            x_buf[*sets_read] = value;
            channel_idx = 1; // tiếp theo sẽ là Y
        }
        else if (dataType == 1)
        { // Y
            y_buf[*sets_read] = value;
            channel_idx = 2; // tiếp theo sẽ là Z
        }
        else if (dataType == 2)
        { // Z
            z_buf[*sets_read] = value;
            // Đã có đủ bộ X,Y,Z, tăng chỉ số bộ
            (*sets_read)++;
            channel_idx = 0; // bắt đầu bộ tiếp theo
        }
        else
        {
            // Nếu gặp Temp, bỏ qua (không được cấu hình)
            // Nhưng để an toàn, vẫn giữ nguyên trạng thái channel_idx
        }
    }

    free(tx_buf);
    free(rx_buf);
}