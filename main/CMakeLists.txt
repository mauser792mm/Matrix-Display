idf_component_register(SRCS "Matrix.cpp"
                    INCLUDE_DIRS "."
                    REQUIRES pxmatrix
                             esp_event
                             esp_wifi
                             esp_http_server
                             esp_netif
                             nvs_flash
                             esp_timer)
