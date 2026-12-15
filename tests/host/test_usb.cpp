#include <cstdio>
#include <cstring>

extern "C" {
#include "trans_usb.h"
#include "trans_frame.h"
#include "usbd_def.h"
}

extern "C"
{
USBD_HandleTypeDef hUsbDeviceHS;
}

static USBD_CDC_HandleTypeDef s_cdc;
static uint8_t s_tx_result = USBD_OK;
static const uint8_t *s_last_ptr = nullptr;
static uint16_t s_last_len = 0;
static int s_send_count = 0;
static uint8_t s_sent[12][TRANS_FRAME_MAX_SIZE];
static uint16_t s_sent_len[12];
static int s_failures = 0;

#define CHECK(cond)                                                              \
    do                                                                           \
    {                                                                            \
        if (!(cond))                                                             \
        {                                                                        \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);          \
            s_failures++;                                                        \
        }                                                                        \
    } while (0)

extern "C" uint8_t CDC_Transmit_HS(uint8_t *Buf, uint16_t Len)
{
    s_last_ptr = Buf;
    s_last_len = Len;
    if (s_tx_result == USBD_OK)
    {
        if ((s_send_count < 12) && (Len <= TRANS_FRAME_MAX_SIZE))
        {
            std::memcpy(s_sent[s_send_count], Buf, Len);
            s_sent_len[s_send_count] = Len;
        }
        s_send_count++;
        s_cdc.TxState = 1U;
    }
    return s_tx_result;
}

static void complete_tx()
{
    s_cdc.TxState = 0U;
    trans_usb_poll();
}

int main()
{
    uint8_t frame[TRANS_FRAME_MAX_SIZE] = {0};
    for (uint16_t i = 0; i < sizeof(frame); i++)
    {
        frame[i] = static_cast<uint8_t>(i + 1U);
    }

    CHECK(trans_usb_ready() == 0U);
    CHECK(trans_usb_tx(frame, 31U) == 0U);
    CHECK(trans_usb_tx_error_count() == 1U);

    hUsbDeviceHS.pClassData = &s_cdc;
    hUsbDeviceHS.dev_state = USBD_STATE_CONFIGURED;
    s_cdc.TxState = 0U;
    s_tx_result = USBD_OK;
    CHECK(trans_usb_ready() == 1U);

    CHECK(trans_usb_tx(frame, 31U) == 1U);
    CHECK(s_send_count == 1);
    CHECK(s_last_len == 31U);
    CHECK(s_cdc.TxState != 0U);
    CHECK(std::memcmp(s_sent[0], frame, 31U) == 0);

    uint8_t caller[31];
    std::memset(caller, 0x11, sizeof(caller));
    CHECK(trans_usb_tx(caller, sizeof(caller)) == 1U);
    CHECK(s_send_count == 1);
    std::memset(caller, 0xAA, sizeof(caller));
    complete_tx();
    CHECK(s_send_count == 2);
    CHECK(s_last_ptr != caller);
    CHECK(s_sent_len[1] == sizeof(caller));
    for (std::size_t i = 0; i < sizeof(caller); i++)
    {
        CHECK(s_sent[1][i] == 0x11U);
    }

    const uint8_t a[3] = {0xA1U, 0xA2U, 0xA3U};
    const uint8_t b[3] = {0xB1U, 0xB2U, 0xB3U};
    const uint8_t c[3] = {0xC1U, 0xC2U, 0xC3U};
    const uint8_t d[3] = {0xD1U, 0xD2U, 0xD3U};
    CHECK(trans_usb_tx(a, sizeof(a)) == 1U);
    CHECK(trans_usb_tx(b, sizeof(b)) == 1U);
    CHECK(trans_usb_tx(c, sizeof(c)) == 1U);
    CHECK(trans_usb_tx(d, sizeof(d)) == 0U);
    CHECK(trans_usb_tx_busy_count() == 1U);

    complete_tx();
    complete_tx();
    complete_tx();
    complete_tx();
    CHECK(s_send_count == 5);
    CHECK(std::memcmp(s_sent[2], a, sizeof(a)) == 0);
    CHECK(std::memcmp(s_sent[3], b, sizeof(b)) == 0);
    CHECK(std::memcmp(s_sent[4], c, sizeof(c)) == 0);

    s_tx_result = USBD_BUSY;
    CHECK(trans_usb_tx(frame, 31U) == 1U);
    CHECK(trans_usb_tx_busy_count() == 2U);
    s_tx_result = USBD_OK;
    trans_usb_poll();
    CHECK(s_send_count == 6);
    CHECK(s_cdc.TxState != 0U);
    complete_tx();

    s_tx_result = 3U;
    CHECK(trans_usb_tx(frame, 31U) == 1U);
    CHECK(trans_usb_tx_error_count() == 2U);
    s_tx_result = USBD_OK;
    trans_usb_poll();
    CHECK(s_send_count == 7);
    complete_tx();

    CHECK(trans_usb_tx(nullptr, 5U) == 0U);
    CHECK(trans_usb_tx(frame, 0U) == 0U);
    CHECK(trans_usb_tx(frame, (TRANS_FRAME_MAX_SIZE + 1U)) == 0U);

    CHECK(trans_usb_tx(a, sizeof(a)) == 1U);
    CHECK(trans_usb_tx(b, sizeof(b)) == 1U);
    hUsbDeviceHS.dev_state = 0U;
    trans_usb_poll();
    CHECK(trans_usb_ready() == 0U);
    hUsbDeviceHS.dev_state = USBD_STATE_CONFIGURED;
    s_cdc.TxState = 0U;
    s_tx_result = USBD_OK;
    CHECK(trans_usb_tx(c, sizeof(c)) == 1U);
    CHECK(s_send_count == 9);
    CHECK(std::memcmp(s_sent[8], c, sizeof(c)) == 0);
    complete_tx();

    const uint8_t input[5] = {1U, 2U, 3U, 4U, 5U};
    uint8_t output[8] = {0};
    trans_usb_rx_isr(input, sizeof(input));
    CHECK(trans_usb_read(output, sizeof(output)) == 5U);
    CHECK(std::memcmp(input, output, sizeof(input)) == 0);

    trans_usb_rx_isr(nullptr, 5U);
    CHECK(trans_usb_read(nullptr, 5U) == 0U);

    uint8_t bulk[512];
    for (int i = 0; i < 512; i++)
    {
        bulk[i] = static_cast<uint8_t>(i);
    }
    trans_usb_rx_isr(bulk, sizeof(bulk));
    CHECK(trans_usb_overflow_count() == 1U);
    CHECK(trans_usb_read(output, 0U) == 0U);
    for (int i = 0; i < 511; i++)
    {
        uint8_t byte = 0U;
        CHECK(trans_usb_read(&byte, 1U) == 1U);
        CHECK(byte == static_cast<uint8_t>(i));
    }
    CHECK(trans_usb_read(output, 1U) == 0U);

    if (s_failures == 0)
    {
        std::printf("ALL USB BACKEND TESTS PASSED\n");
        return 0;
    }

    std::printf("FAILURES: %d\n", s_failures);
    return 1;
}
