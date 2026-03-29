idf_component_register(SRCS "main.cpp"
                            "../share/proto/robot_comm.pb.c"
                            "../share/proto/vision_detection.pb.c"
                            "../share/proto/zss_cmd.pb.c"
                            "../share/proto/zss_cmd_type.pb.c"
                            "device_esp32.cpp"
                            "robot_esp32.cpp"
                    INCLUDE_DIRS "."
                                 "../share/proto")