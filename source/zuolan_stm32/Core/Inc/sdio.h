#ifndef __SDIO_H__
#define __SDIO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern SD_HandleTypeDef hsd;

HAL_StatusTypeDef SD_Card_Init(void);

#ifdef __cplusplus
}
#endif

#endif
