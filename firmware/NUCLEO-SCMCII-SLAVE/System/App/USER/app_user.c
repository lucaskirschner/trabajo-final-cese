/******************************************************************************
 * Copyright (c) 2026, Lucas Kirschner <kirschnerlucas1@gmail.com>
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 *
 * SPDX-License-Identifier: MIT
 ******************************************************************************/

/**
 * @file    app_user.c
 * @author  Lucas Kirschner <kirschnerlucas1@gmail.com>
 * @date    2026-05-27
 * @brief   Device integration demonstration.
 *
 * @details
 * A local user button requests acquisition and wireless transmission
 * of the digital input image to the coordinator.
 *
 * Digital output commands received from the coordinator are processed
 * through the app_dout public API.
 *
 * RS485 test commands received from the coordinator trigger local
 * generation and transmission of a predefined ASCII message through
 * the app_rs485 public API.
 *
 * Application service APIs are used for communication and digital I/O.
 * User LEDs and the user button are accessed directly through HAL.
 *
 * @ingroup app_user
 * @{
 */

/* Includes ------------------------------------------------------------------*/

#include "cmsis_os2.h"

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

/* Private includes ----------------------------------------------------------*/

/* USER CODE BEGIN Includes */

#include "main.h"
#include "app_user.h"
#include "app_radio.h"
#include "app_din.h"
#include "app_dout.h"
#include "app_rs485.h"
#include "swo.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/

/* USER CODE BEGIN PTD */

typedef struct
{
    bool active;
    bool escaped;
    uint8_t count;
    uint8_t type;
    uint32_t last_tick;
} app_user_rx_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/

/* USER CODE BEGIN PD */

#define APP_USER_PEER_ADDRESS       APP_RADIO_COORDINATOR_ADDRESS

#define APP_USER_POLL_MS            10u
#define APP_USER_DEBOUNCE_MS        30u
#define APP_USER_ACTIVITY_MS        300u
#define APP_USER_FRAME_MS           500u
#define APP_USER_BYTE_GAP_MS        20u

#define APP_USER_RS485_BYTE_GAP_MS  10u

#define APP_USER_SOF                0x7Eu
#define APP_USER_ESC                0x7Du

#define APP_USER_DIN                0x01u
#define APP_USER_DOUT               0x02u
#define APP_USER_RS485              0x03u

#define APP_USER_RS485_TEST         0x01u
#define APP_USER_RS485_MESSAGE      "SCMCII - LINK OK"

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

static app_user_rx_t rx;

static bool button_raw;
static bool button_stable;
static uint32_t button_changed;

static bool activity;
static uint32_t activity_start;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/

/* USER CODE BEGIN PFP */

static uint32_t app_user_ticks(uint32_t ms);

static void app_user_error(const char *operation, int status);

static void app_user_activity(void);

static bool app_user_button_pressed(void);

static bool app_user_send_byte(uint8_t data);

static bool app_user_send_escaped(uint8_t data);

static bool app_user_send(uint8_t type, uint8_t data);

static bool app_user_decode(uint8_t byte, uint8_t *type, uint8_t *data);

static void app_user_rs485_test(void);

static void app_user_receive(void);

static void app_user_on_button(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/

/* USER CODE BEGIN 0 */

/* Convert milliseconds to kernel ticks, rounding up. */
static uint32_t app_user_ticks(uint32_t ms)
{
    return (uint32_t)(
        ((uint64_t)ms * osKernelGetTickFreq() + 999u) / 1000u);
}

static void app_user_error(const char *operation, int status)
{
    printf("[APP_USER] ERROR %s: %d\r\n",
           operation,
           status);
}

static void app_user_activity(void)
{
    activity = true;
    activity_start = osKernelGetTickCount();

    HAL_GPIO_WritePin(
        YE_LED_GPIO_Port,
        YE_LED_Pin,
        GPIO_PIN_RESET);
}

/* One event per debounced rising edge. */
static bool app_user_button_pressed(void)
{
    bool raw =
        HAL_GPIO_ReadPin(
            USER_BUTTON_GPIO_Port,
            USER_BUTTON_Pin) == GPIO_PIN_SET;

    uint32_t now = osKernelGetTickCount();

    if (raw != button_raw)
    {
        button_raw = raw;
        button_changed = now;
    }

    if ((raw != button_stable) &&
        ((uint32_t)(now - button_changed) >=
         app_user_ticks(APP_USER_DEBOUNCE_MS)))
    {
        button_stable = raw;

        return raw;
    }

    return false;
}

/* Queue acceptance is not a confirmation of over-the-air delivery. */
static bool app_user_send_byte(uint8_t data)
{
    app_radio_status_t status;

    status = app_radio_send(
        APP_USER_PEER_ADDRESS,
        data);

    if (status != APP_RADIO_OK)
    {
        app_user_error("Radio TX queue", (int)status);

        return false;
    }

    osDelay(app_user_ticks(APP_USER_BYTE_GAP_MS));

    return true;
}

static bool app_user_send_escaped(uint8_t data)
{
    if ((data == APP_USER_SOF) ||
        (data == APP_USER_ESC))
    {
        return app_user_send_byte(APP_USER_ESC) &&
               app_user_send_byte((uint8_t)(data ^ 0x20u));
    }

    return app_user_send_byte(data);
}

/* Logical frame: SOF, escaped type, escaped payload. */
static bool app_user_send(uint8_t type, uint8_t data)
{
    app_user_activity();

    return app_user_send_byte(APP_USER_SOF) &&
           app_user_send_escaped(type) &&
           app_user_send_escaped(data);
}

/* A new delimiter or a timeout discards an incomplete logical frame. */
static bool app_user_decode(uint8_t byte, uint8_t *type, uint8_t *data)
{
    uint32_t now = osKernelGetTickCount();

    if (rx.active &&
        ((uint32_t)(now - rx.last_tick) >=
         app_user_ticks(APP_USER_FRAME_MS)))
    {
        rx.active = false;
    }

    if (byte == APP_USER_SOF)
    {
        rx = (app_user_rx_t)
        {
            .active = true,
            .last_tick = now
        };

        return false;
    }

    if (!rx.active)
    {
        return false;
    }

    rx.last_tick = now;

    if (rx.escaped)
    {
        rx.escaped = false;

        if ((byte != (APP_USER_SOF ^ 0x20u)) &&
            (byte != (APP_USER_ESC ^ 0x20u)))
        {
            rx.active = false;

            return false;
        }

        byte ^= 0x20u;
    }
    else if (byte == APP_USER_ESC)
    {
        rx.escaped = true;

        return false;
    }

    if (rx.count == 0u)
    {
        rx.type = byte;
        rx.count = 1u;

        return false;
    }

    *type = rx.type;
    *data = byte;

    rx.active = false;

    return true;
}

/**
 * @brief Generate and transmit the predefined RS485 test message.
 *
 * @details
 * The complete ASCII message is generated locally after receiving
 * a valid RS485 test command from the coordinator.
 *
 * Each byte is submitted through the app_rs485 public API.
 * A short delay between requests allows the RS485 service task
 * to process pending transmission requests.
 *
 * The message includes CR and LF characters for proper presentation
 * in the serial terminal.
 *
 * APP_RS485_OK indicates queue acceptance. Physical transmission
 * remains the responsibility of app_rs485_task().
 */
static void app_user_rs485_test(void)
{
    static const char message[] =
        APP_USER_RS485_MESSAGE "\r\n";

    const char *p;

    app_rs485_status_t status;

    app_user_activity();

    printf(
        "[APP_USER] RS485 TX message: %s\r\n",
        APP_USER_RS485_MESSAGE);

    /*
     * Submit each character to the RS485 transmission queue.
     * The terminating null character is not transmitted.
     */
    for (p = message; *p != '\0'; ++p)
    {
        status = app_rs485_send((uint8_t)*p);

        if (status != APP_RS485_OK)
        {
            app_user_error("RS485 TX request", (int)status);

            return;
        }

        osDelay(app_user_ticks(APP_USER_RS485_BYTE_GAP_MS));
    }

    app_user_activity();

    printf("[APP_USER] RS485 message queued\r\n");
}

/**
 * @brief Process messages received from the coordinator.
 *
 * @details
 * Digital output commands update the local output image.
 *
 * A valid RS485 test command triggers transmission of the
 * predefined message generated locally by the device.
 */
static void app_user_receive(void)
{
    uint16_t source;
    uint8_t byte;
    uint8_t type;
    uint8_t data;

    app_radio_status_t status;

    status = app_radio_receive(&source, &byte);

    if (status == APP_RADIO_E_QUEUE_EMPTY)
    {
        return;
    }

    if (status != APP_RADIO_OK)
    {
        app_user_error("Radio RX", (int)status);

        return;
    }

    if ((source != APP_USER_PEER_ADDRESS) ||
        !app_user_decode(byte, &type, &data))
    {
        return;
    }

    app_user_activity();

    if (type == APP_USER_DOUT)
    {
        app_dout_status_t dout_status;

        dout_status = app_dout_set_outputs(data);

        if (dout_status == APP_DOUT_OK)
        {
            printf(
                "[APP_USER] Remote DOUT update queued: 0x%02X\r\n",
                (unsigned int)data);
        }
        else
        {
            app_user_error("DOUT queue", (int)dout_status);
        }
    }
    else if (type == APP_USER_RS485)
    {
        /*
         * Validate the requested RS485 operation before generating
         * the local test message.
         */
        if (data == APP_USER_RS485_TEST)
        {
            printf("[APP_USER] Remote RS485 command received\r\n");

            app_user_rs485_test();
        }
        else
        {
            app_user_error("Unknown RS485 command", (int)data);
        }
    }
    else
    {
        app_user_error("Unexpected message type", (int)type);
    }
}

/**
 * @brief Acquire and transmit the local digital input image.
 *
 * @details
 * A debounced user button event triggers acquisition of the latest
 * digital input image and its transmission to the coordinator.
 */
static void app_user_on_button(void)
{
    uint8_t image;

    app_din_status_t status;

    status = app_din_read(&image);

    if (status != APP_DIN_OK)
    {
        app_user_error("DIN read", (int)status);

        return;
    }

    printf(
        "[APP_USER] Local DIN acquired: 0x%02X\r\n",
        (unsigned int)image);

    if (app_user_send(APP_USER_DIN, image))
    {
        printf("[APP_USER] DIN report queued\r\n");
    }
}

/* USER CODE END 0 */

/**
 * @brief User application task for the integration demonstration.
 *
 * @param argument Task argument. Not used.
 */
void app_user_task(void * argument)
{
    (void)argument;

    /* USER CODE BEGIN app_init */

    HAL_GPIO_WritePin(
        RE_LED_GPIO_Port,
        RE_LED_Pin,
        GPIO_PIN_SET);

    HAL_GPIO_WritePin(
        YE_LED_GPIO_Port,
        YE_LED_Pin,
        GPIO_PIN_SET);

    HAL_GPIO_WritePin(
        GR_LED_GPIO_Port,
        GR_LED_Pin,
        GPIO_PIN_SET);

    printf("\r\n[APP_USER] Device integration demonstration\r\n");

    printf(
        "[APP_USER] Peer: 0x%04X\r\n",
        (unsigned int)APP_USER_PEER_ADDRESS);

    /*
     * Request the safe output image at application startup.
     */
    app_dout_status_t status;

    status = app_dout_set_outputs(0x00u);

    if (status != APP_DOUT_OK)
    {
        app_user_error("Initial DOUT queue", (int)status);
    }

    button_raw =
        HAL_GPIO_ReadPin(
            USER_BUTTON_GPIO_Port,
            USER_BUTTON_Pin) == GPIO_PIN_SET;

    button_stable = button_raw;
    button_changed = osKernelGetTickCount();

    HAL_GPIO_WritePin(
        GR_LED_GPIO_Port,
        GR_LED_Pin,
        GPIO_PIN_RESET);

    printf("[APP_USER] Application ready\r\n");

    /* USER CODE END app_init */

    for (;;)
    {
        /* USER CODE BEGIN app_task */

        app_user_receive();

        if (app_user_button_pressed())
        {
            app_user_on_button();
        }

        if (activity &&
            ((uint32_t)(osKernelGetTickCount() - activity_start) >=
             app_user_ticks(APP_USER_ACTIVITY_MS)))
        {
            activity = false;

            HAL_GPIO_WritePin(
                YE_LED_GPIO_Port,
                YE_LED_Pin,
                GPIO_PIN_SET);
        }

        /* USER CODE END app_task */

        osDelay(app_user_ticks(APP_USER_POLL_MS));
    }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/** @} */
