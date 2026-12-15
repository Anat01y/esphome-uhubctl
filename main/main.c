/*
 * ESP32-S3 uhubctl firmware.
 *
 * Connect a USB hub to the ESP32-S3 USB OTG port. A REPL runs on UART0
 * (the "UART" USB port on DevKitC boards). Then use the familiar command:
 *
 *   uhubctl                      show port status
 *   uhubctl -p 2 -a off          power off port 2
 *   uhubctl -p 1-3 -a cycle -d 5 power cycle ports 1..3 with a 5 s off time
 */
#include <stdio.h>
#include "esp_log.h"
#include "esp_console.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "usb_hub.h"
#include "uhubctl_cmd.h"

static const char *TAG = "main";

static int cmd_restart(int argc, char **argv)
{
    esp_restart();
    return 0;
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(uhub_init());
    ESP_LOGI(TAG, "USB host ready, waiting for a hub on the OTG port");

    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t repl_cfg = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_cfg.prompt = "uhubctl>";
    repl_cfg.max_cmdline_length = 256;
    esp_console_dev_uart_config_t uart_cfg = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&uart_cfg, &repl_cfg, &repl));

    ESP_ERROR_CHECK(esp_console_register_help_command());
    uhubctl_register_commands();
    const esp_console_cmd_t restart_cmd = {
        .command = "restart",
        .help = "Reboot the ESP32-S3",
        .func = cmd_restart,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&restart_cmd));

    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}
