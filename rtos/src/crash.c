#include <stdio.h>
#include <string.h>

#include "esp_core_dump.h"
#include "esp_err.h"
#include "esp_log.h"

#include "comms.h"
#include "config.h"
#include "crash.h"

static const char *TAG = "crash";

// filled in at boot if there was a saved crash, empty otherwise. each fits in one MSG_LEN message
static char what_line[MSG_LEN];    // "last crash: <reason> (task <name>)"
static char where_line[MSG_LEN];   // "last crash backtrace: 0x... 0x... elf <hash>"

#define MAX_BT_SHOWN 6   // 6 addresses + "(rest corrupted)" + the elf hash still fit in MSG_LEN

void crash_check(void)
{
    if (esp_core_dump_image_check() != ESP_OK) {
        return;   // no crash saved (or it's damaged): normal boot
    }

    esp_core_dump_summary_t summary;
    if (esp_core_dump_get_summary(&summary) != ESP_OK) {
        ESP_LOGW(TAG, "theres a saved crash but it couldnt be read");
        esp_core_dump_image_erase();
        return;
    }

    char reason[64] = "unknown";
    esp_core_dump_get_panic_reason(reason, sizeof(reason));
    snprintf(what_line, sizeof(what_line), "last crash: %s (task %s)", reason, summary.exc_task);

    // backtrace: the address that crashed first, then the functions that called it.
    // console.py looks these up in the firmware.elf it was built from to get file:line
    int len = snprintf(where_line, sizeof(where_line), "last crash backtrace:");
    uint32_t depth = summary.exc_bt_info.depth;
    if (depth == 0) {
        len += snprintf(where_line + len, sizeof(where_line) - len, " 0x%08lx", (unsigned long)summary.exc_pc);
    }
    for (uint32_t i = 0; i < depth && i < MAX_BT_SHOWN; i++) {
        len += snprintf(where_line + len, sizeof(where_line) - len, " 0x%08lx", (unsigned long)summary.exc_bt_info.bt[i]);
    }
    // which build crashed: console.py only decodes the addresses if its firmware.elf has the same hash
    snprintf(where_line + len, sizeof(where_line) - len, "%s elf %s",
             summary.exc_bt_info.corrupted ? " (rest corrupted)" : "", (const char *)summary.app_elf_sha256);

    ESP_LOGW(TAG, "%s", what_line);
    ESP_LOGW(TAG, "%s", where_line);

    // its in ram now. clear it so the next normal reboot doesnt report the same crash again
    esp_core_dump_image_erase();
}

void crash_send(void)
{
    if (what_line[0]) {
        comms_send(what_line);
        comms_send(where_line);
    }
}
