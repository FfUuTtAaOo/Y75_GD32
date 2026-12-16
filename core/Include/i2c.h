#ifndef _I2C_H_
#define _I2C_H_

#include "main.h"

/* AT24C04 挂在 I2C1 上：PB10 = SCL，PB11 = SDA */
#define EEPROM_I2C_PERIPH       I2C1

void i2c_init(void);
void i2c_bus_reset(void);

#endif
