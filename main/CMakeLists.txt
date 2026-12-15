idf_component_register(
    SRCS "main.c" "usb_hub.c" "uhubctl_cmd.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES usb console nvs_flash
)

# The hub layer runs on the HCD (host controller driver) directly, which is a private
# API of the ESP-IDF usb component. Tested with ESP-IDF v5.5.
target_include_directories(${COMPONENT_LIB} PRIVATE "$ENV{IDF_PATH}/components/usb/private_include")
