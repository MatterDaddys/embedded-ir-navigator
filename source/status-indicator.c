#include <status-indicator.h>
#include <stddef.h>
#include <stdint.h>
#include "peripherals.h"
#define COLOR_50_V0 0xD2U
#define COLOR_50_V1 0x49U
#define COLOR_50_V2 0x24U
#define BUFF_LENGTH (3U * 3U * 8U * 8U)

volatile led_status_t current_status = Default;
volatile bool isTransferCompleted    = true;
volatile bool last_transfer_ok       = true;

AT_NONCACHEABLE_SECTION(uint8_t srcAddr[BUFF_LENGTH]);

static const uint8_t CIRCLE_PATTERN[8] = {
    0x3CU, /* 0011 1100 -> row 0: LEDs 2, 3, 4, 5   */
    0x42U, /* 0100 0010 -> row 1: LEDs 9, 14        */
    0x81U, /* 1000 0001 -> row 2: LEDs 16, 23       */
    0x81U, /* 1000 0001 -> row 3: LEDs 24, 31       */
    0x81U, /* 1000 0001 -> row 4: LEDs 32, 39       */
    0x81U, /* 1000 0001 -> row 5: LEDs 40, 47       */
    0x42U, /* 0100 0010 -> row 6: LEDs 49, 54       */
    0x3CU  /* 0011 1100 -> row 7: LEDs 58, 59, 60, 61 */
};

static const uint8_t NO_STEERING_PATTERN[8] = {
    0x3CU, /* 0011 1100 -> row 0: S oben            */
    0x42U, /* 0100 0010 -> row 1                    */
    0x40U, /* 0100 0000 -> row 2                    */
    0x38U, /* 0011 1000 -> row 3: S Mitte           */
    0x1CU, /* 0001 1100 -> row 4                    */
    0x02U, /* 0000 0010 -> row 5                    */
    0x42U, /* 0100 0010 -> row 6                    */
    0x3CU  /* 0011 1100 -> row 7: S unten           */
};

static const uint8_t NO_CAM_PATTERN[8] = {
    0x3CU, /* 0011 1100 -> Reihe 0: C oben            */
    0x42U, /* 0100 0010 -> Reihe 1                    */
    0x40U, /* 0100 0000 -> Reihe 2                    */
    0x40U, /* 0100 0000 -> Reihe 3                    */
    0x40U, /* 0100 0000 -> Reihe 4                    */
    0x40U, /* 0100 0000 -> Reihe 5                    */
    0x42U, /* 0100 0010 -> Reihe 6                    */
    0x3CU  /* 0011 1100 -> Reihe 7: C unten           */
};

static const uint8_t ACCELERATION_PATTERN[8] = {
    0x18U, /* 0001 1000 -> Reihe 0: Pfeilspitze       */
    0x3CU, /* 0011 1100 -> Reihe 1                    */
    0x5AU, /* 0101 1010 -> Reihe 2                    */
    0x99U, /* 1001 1001 -> Reihe 3                    */
    0x18U, /* 0001 1000 -> Reihe 4: Pfeilschaft       */
    0x18U, /* 0001 1000 -> Reihe 5                    */
    0x18U, /* 0001 1000 -> Reihe 6                    */
    0x18U  /* 0001 1000 -> Reihe 7                    */
};

static const uint8_t FREERUNNING_PATTERN[8] = {
    0x7EU, /* 0111 1110 -> Reihe 0: F oben            */
    0x40U, /* 0100 0000 -> Reihe 1                    */
    0x40U, /* 0100 0000 -> Reihe 2                    */
    0x7CU, /* 0111 1100 -> Reihe 3: F Mitte           */
    0x40U, /* 0100 0000 -> Reihe 4                    */
    0x40U, /* 0100 0000 -> Reihe 5                    */
    0x40U, /* 0100 0000 -> Reihe 6                    */
    0x40U  /* 0100 0000 -> Reihe 7                    */
};


static void set_led_blue(uint8_t *buf, size_t led_index, uint8_t b0, uint8_t b1, uint8_t b2)
{

    /* Pro LED 9 Bytes: G (+0..+2), R (+3..+5), B (+6..+8) */

	if (led_index >= 64U) { return; }

    size_t offset = led_index * 9U + 6U;
    buf[offset + 0U] = b0;
    buf[offset + 1U] = b1;
    buf[offset + 2U] = b2;
}

static void set_led_red(uint8_t *buf, size_t led_index, uint8_t r0, uint8_t r1, uint8_t r2)
{

	if (led_index >= 64U) { return; }

	size_t offset = led_index * 9U + 3U;
    buf[offset + 0U] = r0;
    buf[offset + 1U] = r1;
    buf[offset + 2U] = r2;
}

static void set_led_green(uint8_t *buf, size_t led_index, uint8_t g0, uint8_t g1, uint8_t g2)
{

	if (led_index >= 64U) { return; }

	size_t offset = led_index * 9U;
    buf[offset + 0U] = g0;
    buf[offset + 1U] = g1;
    buf[offset + 2U] = g2;
}


static void clear_buffer(uint8_t *buf){
	for (size_t i = 0; i < BUFF_LENGTH; i += 3) {
			// 0b100100100100100100100100 = 0x924924
			buf[i + 0] = 0x92;
			buf[i + 1] = 0x49;
			buf[i + 2] = 0x24;
		}

}

static void fill_buffer_default(uint8_t *buf)
{
    clear_buffer(buf);
    for (size_t row = 0U; row < 8U; row++)
    {
        for (size_t col = 0U; col < 8U; col++)
        {
            if ((CIRCLE_PATTERN[row] & (1U << (7U - col))) != 0U)
            {
                size_t led_index = row * 8U + col;
                set_led_blue(buf, led_index, COLOR_50_V0, COLOR_50_V1, COLOR_50_V2);
            }
        }
    }
}

static void fill_buffer_no_steering(uint8_t *buf)
{
    clear_buffer(buf);

    for (size_t row = 0U; row < 8U; row++)
    {
        for (size_t col = 0U; col < 8U; col++)
        {
            if ((NO_STEERING_PATTERN[row] & (1U << (7U - col))) != 0U)
            {
                size_t led_index = row * 8U + col;
                set_led_red(buf, led_index, COLOR_50_V0, COLOR_50_V1, COLOR_50_V2);
            }
        }
    }
}

static void fill_buffer_no_cam(uint8_t *buf)
{
    clear_buffer(buf);

    for (size_t row = 0U; row < 8U; row++)
    {
        for (size_t col = 0U; col < 8U; col++)
        {
            if ((NO_CAM_PATTERN[row] & (1U << (7U - col))) != 0U)
            {
                size_t led_index = row * 8U + col;
                set_led_red(buf, led_index, COLOR_50_V0, COLOR_50_V1, COLOR_50_V2);
            }
        }
    }
}

static void fill_buffer_acceleration(uint8_t *buf)
{
    clear_buffer(buf);

    for (size_t row = 0U; row < 8U; row++)
    {
        for (size_t col = 0U; col < 8U; col++)
        {
            if ((ACCELERATION_PATTERN[row] & (1U << (7U - col))) != 0U)
            {
                size_t led_index = row * 8U + col;
                set_led_green(buf, led_index, COLOR_50_V0, COLOR_50_V1, COLOR_50_V2);
            }
        }
    }
}

static void fill_buffer_freerunning(uint8_t *buf)
{
    clear_buffer(buf);

    for (size_t row = 0U; row < 8U; row++)
    {
        for (size_t col = 0U; col < 8U; col++)
        {
            if ((FREERUNNING_PATTERN[row] & (1U << (7U - col))) != 0U)
            {
                size_t led_index = row * 8U + col;
                set_led_green(buf, led_index, COLOR_50_V0, COLOR_50_V1, COLOR_50_V2);
            }
        }
    }
}

bool status_indicator_update_buffer(led_status_t new_status)
{
    if (!isTransferCompleted)
    {
        return false; /* DMA liest gerade noch aus srcAddr */
    }

    switch (new_status)
    {
        case Default:
            fill_buffer_default(srcAddr);
            break;
        case NoSteering:
            fill_buffer_no_steering(srcAddr);
            break;
        case NoCam:
            fill_buffer_no_cam(srcAddr);
            break;
        case Acceleration:
            fill_buffer_acceleration(srcAddr);
            break;
        case Freerunning:
            fill_buffer_freerunning(srcAddr);
            break;
        default:
            fill_buffer_default(srcAddr);
            break;
    }

    return true;
}

bool status_indicator_send_buffer(void)
{
    dspi_transfer_t masterXfer = {0};

    if (!isTransferCompleted)
    {
        return false;
    }

    isTransferCompleted    = false;
    masterXfer.txData      = srcAddr;
    masterXfer.rxData      = NULL;
    masterXfer.dataSize    = BUFF_LENGTH;
    masterXfer.configFlags = kDSPI_MasterCtar0 | kDSPI_MasterPcs0 | kDSPI_MasterPcsContinuous;

    if (kStatus_Success !=
        DSPI_MasterTransferEDMA(SPI0_PERIPHERAL, &ws2812b_spi0_edma_handle, &masterXfer))
    {
        isTransferCompleted = true; /* verhindert dauerhafte Sperre bei Startfehler */
        last_transfer_ok    = false;
        return false;
    }

    return true;
}

void ws2812b_spi0_edma_handler(SPI_Type *base,
                               dspi_master_edma_handle_t *handle,
                               status_t status,
                               void *userData)
{
    (void)base;
    (void)handle;
    (void)userData;

    last_transfer_ok    = (status == kStatus_Success);
    isTransferCompleted = true;
}
