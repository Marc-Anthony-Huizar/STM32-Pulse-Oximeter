#include "main.h"

extern I2C_HandleTypeDef hi2c1;

void I2C1_Recover(void)
{
    HAL_I2C_DeInit(&hi2c1);
    HAL_I2C_Init(&hi2c1);
}
