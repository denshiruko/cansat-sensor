idf_component_register(SRCS "BNO055.cpp" "vector3d.cpp"
                    INCLUDE_DIRS "include"
                    REQUIRES i2c_slave
)
