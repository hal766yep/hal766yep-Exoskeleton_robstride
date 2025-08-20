/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.h
 * @brief          : Header for main.c file.
 *                   This file contains the common defines of the application.
 ******************************************************************************
 * @attention
 *
 * <h2><center>&copy; Copyright (c) 2025 STMicroelectronics.
 * All rights reserved.</center></h2>
 *
 * This software component is licensed by ST under BSD 3-Clause license,
 * the "License"; You may not use this file except in compliance with the
 * License. You may obtain a copy of the License at:
 *                        opensource.org/licenses/BSD-3-Clause
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C"
{
#endif

  /* Includes ------------------------------------------------------------------*/
  // #include "stm32f1xx_hal.h"
#include <stdint.h>
#include <windows.h>

  typedef struct
  {
    uint32_t StdId; /*!< Specifies the standard identifier.
                         This parameter must be a number between Min_Data = 0 and Max_Data = 0x7FF. */

    uint32_t ExtId; /*!< Specifies the extended identifier.
                         This parameter must be a number between Min_Data = 0 and Max_Data = 0x1FFFFFFF. */

    uint32_t IDE; /*!< Specifies the type of identifier for the message that will be transmitted.
                       This parameter can be a value of @ref CAN_identifier_type */

    uint32_t RTR; /*!< Specifies the type of frame for the message that will be transmitted.
                       This parameter can be a value of @ref CAN_remote_transmission_request */

    uint32_t DLC; /*!< Specifies the length of the frame that will be transmitted.
                       This parameter must be a number between Min_Data = 0 and Max_Data = 8. */

    // FunctionalState TransmitGlobalTime; /*!< Specifies whether the timestamp counter value captured on start
    //                         of frame transmission, is sent in DATA6 and DATA7 replacing pData[6] and pData[7].
    //                         @note: Time Triggered Communication Mode must be enabled.
    //                         @note: DLC must be programmed as 8 bytes, in order these 2 bytes are sent.
    //                         This parameter can be set to ENABLE or DISABLE. */

  } CAN_TxHeaderTypeDef;
  typedef struct
  {
    uint32_t StdId; /*!< Specifies the standard identifier.
                         This parameter must be a number between Min_Data = 0 and Max_Data = 0x7FF. */

    uint32_t ExtId; /*!< Specifies the extended identifier.
                         This parameter must be a number between Min_Data = 0 and Max_Data = 0x1FFFFFFF. */

    uint32_t IDE; /*!< Specifies the type of identifier for the message that will be transmitted.
                       This parameter can be a value of @ref CAN_identifier_type */

    uint32_t RTR; /*!< Specifies the type of frame for the message that will be transmitted.
                       This parameter can be a value of @ref CAN_remote_transmission_request */

    uint32_t DLC; /*!< Specifies the length of the frame that will be transmitted.
                       This parameter must be a number between Min_Data = 0 and Max_Data = 8. */

    uint32_t Timestamp; /*!< Specifies the timestamp counter value captured on start of frame reception.
                            @note: Time Triggered Communication Mode must be enabled.
                            This parameter must be a number between Min_Data = 0 and Max_Data = 0xFFFF. */

    // uint32_t FilterMatchIndex; /*!< Specifies the index of matching acceptance filter element.
    //                         This parameter must be a number between Min_Data = 0 and Max_Data = 0xFF. */

  } CAN_RxHeaderTypeDef;
#define CAN_ID_STD (0x00000000U)     /*!< Standard Id */
#define CAN_ID_EXT (0x00000004U)     /*!< Extended Id */
#define CAN_RTR_DATA (0x00000000U)   /*!< Data frame   */
#define CAN_RTR_REMOTE (0x00000002U) /*!< Remote frame */
  /* Private includes ----------------------------------------------------------*/
  /* USER CODE BEGIN Includes */

  /* USER CODE END Includes */

  /* Exported types ------------------------------------------------------------*/
  /* USER CODE BEGIN ET */

  /* USER CODE END ET */

  /* Exported constants --------------------------------------------------------*/
  /* USER CODE BEGIN EC */

  /* USER CODE END EC */

  /* Exported macro ------------------------------------------------------------*/
  /* USER CODE BEGIN EM */

  /* USER CODE END EM */

  /* Exported functions prototypes ---------------------------------------------*/
  void Error_Handler(void);

  /* USER CODE BEGIN EFP */

  /* USER CODE END EFP */

  /* Private defines -----------------------------------------------------------*/
  /* USER CODE BEGIN Private defines */

  /* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
