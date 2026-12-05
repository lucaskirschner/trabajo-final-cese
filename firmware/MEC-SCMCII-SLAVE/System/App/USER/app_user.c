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
 * @brief   Radio device reception test.
 *
 * @details
 * Retrieves received radio messages using the app_radio public API
 * and reports their source address and payload through the SWO console.
 *
 * @ingroup app_user
 * @{
 */

/* Includes ------------------------------------------------------------------*/

#include "cmsis_os2.h"

#include <stdint.h>
#include <stdio.h>

/* Private includes ----------------------------------------------------------*/

/* USER CODE BEGIN Includes */

#include "app_user.h"
#include "app_radio.h"
#include "swo.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/

/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/

/* USER CODE BEGIN PD */

/**
 * @brief Radio receive queue polling period in kernel ticks.
 */
#define APP_USER_UPDATE_PERIOD_TICKS     ((uint32_t)10u)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
 * @brief User application task.
 *
 * @param argument Task argument. Not used.
 *
 * @details
 * Periodically checks the radio receive queue and reports received
 * messages through the SWO debug console.
 */
void app_user_task(void * argument)
{
    uint16_t source;
    uint8_t rx_data;
    app_radio_status_t status;

    (void)argument;

    /* USER CODE BEGIN app_init */

    printf("\r\n");
    printf("[APP_USER] App INIT\r\n");
    printf("[APP_USER] Radio device reception test\r\n");
    printf("[APP_USER] Coordinator: 0x%04X\r\n",
           (unsigned int)APP_RADIO_COORDINATOR_ADDRESS);

    /* USER CODE END app_init */

    for (;;)
    {
        /* USER CODE BEGIN app_task */

        status = app_radio_receive(&source, &rx_data);

        if (status == APP_RADIO_OK)
        {
            printf("[APP_USER] RX src=0x%04X data=0x%02X\r\n",
                   (unsigned int)source,
                   (unsigned int)rx_data);
        }
        else if (status != APP_RADIO_E_QUEUE_EMPTY)
        {
            printf("[APP_USER] RX error=%d\r\n",
                   (int)status);
        }

        /* USER CODE END app_task */

        osDelay(APP_USER_UPDATE_PERIOD_TICKS);
    }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/** @} */
