set(html_files "../HTML/ImageTransmission/frontend/gzipped/index.html.gz"
               "../HTML/ImageTransmission/frontend/gzipped/loading.jpg.gz"
               "../HTML/ImageTransmission/frontend/gzipped/favicon.ico.gz"
               "../HTML/ImageTransmission/frontend/gzipped/assets/index.js.gz"
               "../HTML/ImageTransmission/frontend/gzipped/assets/index.css.gz"
               "../HTML/NetworkConfigration/wifi_configuration.html" 
               "../HTML/NetworkConfigration/wifi_configuration_done.html")

idf_component_register(SRCS "src/nvs_UserInfo_manager.c"
                            "src/micro_ros_camera_bridge.c"
                            "src/camera.c"
                            "src/http_server.c"
                            # "src/h264_encoder.c"   # ESP32-P4 专用 H.264 硬件编码器（esp_h264_enc_single_hw.h），S3 无此硬件且本工程未使用
                            "src/wifi_manager.c"
                            "src/i2c_slave.c"
                            "src/button.c"
                            "main.c"
                       PRIV_REQUIRES esp_wifi   nvs_flash
                                     esp_event  esp_http_server
                                     esp_netif  lwip
                                     dns_server button
                                     esp_timer
                       INCLUDE_DIRS "./inc"
                       EMBED_FILES ${html_files})

