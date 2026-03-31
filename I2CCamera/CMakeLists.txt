idf_component_register(SRCS "I2CCamera.cpp"
                    INCLUDE_DIRS "include"
                    REQUIRES i2c_slave esp_driver_gpio esp_driver_i2c
)
