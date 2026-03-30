idf_component_register(SRCS "BME280.cpp"
                    INCLUDE_DIRS "include"
                    REQUIRES i2c_slave
)
