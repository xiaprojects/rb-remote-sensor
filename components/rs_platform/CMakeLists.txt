# The only component with ESP-IDF headers, besides main
idf_component_register(SRCS "src/rs_i2c.c" "src/rs_spi.c" "src/rs_nvs.c" "src/rs_usb.c" "src/rs_uart.c" "src/rs_gpio.c" INCLUDE_DIRS "include"
  REQUIRES rs_core
  PRIV_REQUIRES esp_driver_i2c esp_driver_spi esp_driver_uart esp_driver_gpio esp_driver_usb_serial_jtag nvs_flash esp_timer log hal)
