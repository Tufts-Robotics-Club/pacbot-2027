# VL53L4CD time of flight driver, ported from ST's ULD in stm32duino/VL53L4CD 1.0.5 (BSD 3-clause, see LICENSE)
idf_component_register(SRCS "vl53l4cd.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_driver_i2c)
