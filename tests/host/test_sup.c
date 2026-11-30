// Host unit tests for lib/sup: frames sent with sup_send_frame() are looped
// back into sup_handle_rx_byte() and the parser result is checked.

#include <stdio.h>
#include <string.h>

#include "sup.h"

static uint8_t tx_buf[SUP_MAX_PAYLOAD_SIZE + 8];
static size_t  tx_len;
static int     failures;

#define CHECK(cond)                                                                                                    \
    do                                                                                                                 \
    {                                                                                                                  \
        if (!(cond))                                                                                                   \
        {                                                                                                              \
            fprintf(stderr, "%s:%d: CHECK(%s) failed\n", __FILE__, __LINE__, #cond);                                   \
            failures++;                                                                                                \
        }                                                                                                              \
    } while (0)

void sup_send_byte(const uint8_t tx_byte)
{
    if (tx_len < sizeof(tx_buf))
    {
        tx_buf[tx_len++] = tx_byte;
    }
}

static sup_rx_frame_state_t rx;

static void loopback(const uint8_t* bytes, size_t len)
{
    for (size_t i = 0; i < len; i++)
    {
        sup_handle_rx_byte(bytes[i]);
    }
}

static void test_round_trip(uint8_t payload_size)
{
    uint8_t payload[SUP_MAX_PAYLOAD_SIZE];
    for (uint8_t i = 0; i < payload_size; i++)
    {
        payload[i] = (uint8_t)(i * 7 + 3);
    }

    tx_len = 0;
    sup_init(&rx);
    sup_send_data(payload, payload_size);
    CHECK(tx_len == (size_t)payload_size + 5);
    CHECK(tx_buf[0] == SUP_SOF && tx_buf[tx_len - 1] == SUP_EOF);

    loopback(tx_buf, tx_len);
    CHECK(rx.parsing_result == SUP_RESULT_SUCCESS);
    CHECK(rx.frame.id == SUP_ID_DATA);
    CHECK(rx.frame.payload_size == payload_size);
    CHECK(memcmp(rx.frame.payload, payload, payload_size) == 0);
}

static void test_known_vector(void)
{
    // Must match tools/uploader tests and docs/protocol.md.
    const uint8_t expected[] = {SUP_SOF, SUP_ID_DATA, 0x02, 0x44, 0x55, 0x9E, SUP_EOF};
    const uint8_t payload[]  = {0x44, 0x55};
    tx_len                   = 0;
    sup_send_data(payload, sizeof(payload));
    CHECK(tx_len == sizeof(expected));
    CHECK(memcmp(tx_buf, expected, sizeof(expected)) == 0);
}

static void test_ack_with_optional_byte(void)
{
    const uint8_t info = 0x42;
    tx_len             = 0;
    sup_init(&rx);
    sup_send_ack(SUP_ID_CMD_FW_UPDATE, &info);
    loopback(tx_buf, tx_len);
    CHECK(rx.parsing_result == SUP_RESULT_SUCCESS);
    CHECK(rx.frame.id == SUP_ID_ACK);
    CHECK(rx.frame.payload_size == 2);
    CHECK(rx.frame.payload[0] == SUP_ID_CMD_FW_UPDATE && rx.frame.payload[1] == info);
}

static void test_errors(void)
{
    const uint8_t payload[] = {1, 2, 3};

    tx_len = 0;
    sup_init(&rx);
    sup_send_data(payload, sizeof(payload));
    tx_buf[tx_len - 2] ^= 0xFF;
    loopback(tx_buf, tx_len);
    CHECK(rx.parsing_result == SUP_RESULT_ERROR_CHECKSUM);

    tx_len = 0;
    sup_init(&rx);
    sup_send_data(payload, sizeof(payload));
    tx_buf[tx_len - 1] = 0x00;
    loopback(tx_buf, tx_len);
    CHECK(rx.parsing_result == SUP_RESULT_ERROR_EOF);

    const uint8_t oversized[] = {SUP_SOF, SUP_ID_DATA, SUP_MAX_PAYLOAD_SIZE + 1};
    sup_init(&rx);
    loopback(oversized, sizeof(oversized));
    CHECK(rx.parsing_result == SUP_RESULT_ERROR_SIZE);

    // Parser must recover and accept the next valid frame.
    tx_len = 0;
    sup_send_data(payload, sizeof(payload));
    loopback(tx_buf, tx_len);
    CHECK(rx.parsing_result == SUP_RESULT_SUCCESS);
}

static void test_send_rejects_invalid_args(void)
{
    tx_len = 0;
    sup_send_frame(SUP_ID_DATA, NULL, 1);
    CHECK(tx_len == 0);
}

int main(void)
{
    test_round_trip(0);
    test_round_trip(1);
    test_round_trip(SUP_MAX_PAYLOAD_SIZE);
    test_known_vector();
    test_ack_with_optional_byte();
    test_errors();
    test_send_rejects_invalid_args();

    if (failures)
    {
        fprintf(stderr, "%d check(s) failed\n", failures);
        return 1;
    }
    puts("All SUP tests passed");
    return 0;
}
