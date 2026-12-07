idf_component_register(
    SRCS "test_driver_main.c"
    INCLUDE_DIRS "."
    REQUIRES
        esp_cam_sensor
        esp_sccb_intf
        sensor_init
        driver
        esp_driver_gpio
        esp_driver_isp
        esp_driver_cam
        esp_driver_i2c
        esp_driver_jpeg
        esp_hw_support
        esp_timer
        esp_http_server
        esp_wifi
        esp_wifi_remote
        esp_hosted
        esp_netif
        esp_event
        nvs_flash
        log
        freertos
)
