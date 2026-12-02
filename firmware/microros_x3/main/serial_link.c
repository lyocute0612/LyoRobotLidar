#include "serial_link.h"

#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "sdkconfig.h"
#include <rmw_microros/rmw_microros.h>
#include <uxr/client/profile/transport/custom/custom_transport.h>

static bool open_uart(struct uxrCustomTransport *transport)
{
    (void)transport;
    const uart_config_t config = {
        .baud_rate = CONFIG_LYO_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    return uart_param_config(UART_NUM_0, &config) == ESP_OK &&
           uart_set_pin(UART_NUM_0, 43, 44, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) == ESP_OK &&
           uart_driver_install(UART_NUM_0, 4096, 4096, 0, NULL, 0) == ESP_OK;
}

static bool close_uart(struct uxrCustomTransport *transport)
{
    (void)transport;
    return uart_driver_delete(UART_NUM_0) == ESP_OK;
}

static size_t write_uart(struct uxrCustomTransport *transport, const uint8_t *data, size_t length,
                         uint8_t *error)
{
    (void)transport;
    const int sent = uart_write_bytes(UART_NUM_0, data, length);
    *error = sent < 0;
    return sent < 0 ? 0 : (size_t)sent;
}

static size_t read_uart(struct uxrCustomTransport *transport, uint8_t *data, size_t length,
                        int timeout_ms, uint8_t *error)
{
    (void)transport;
    const TickType_t ticks = timeout_ms > 0 ? pdMS_TO_TICKS(timeout_ms) : 0;
    const int got = uart_read_bytes(UART_NUM_0, data, length, ticks);
    *error = got < 0;
    return got < 0 ? 0 : (size_t)got;
}

bool serial_link_install(rmw_init_options_t *options)
{
    return rmw_uros_options_set_custom_transport(
        true, NULL, open_uart, close_uart, write_uart, read_uart, options) == RMW_RET_OK;
}
