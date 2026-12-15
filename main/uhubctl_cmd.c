/*
 * "uhubctl" console command: a port of uhubctl's command line and actions
 * (https://github.com/mvp/uhubctl) to the ESP32-S3 USB host.
 *
 * Original uhubctl: Copyright (c) 2009-2026 Vadim Mikhailov, GPL-2.0.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_console.h"
#include "esp_err.h"
#include "usb_hub.h"
#include "uhubctl_cmd.h"

#define UHUBCTL_UPSTREAM_VERSION    "2.6.0"
#define FW_VERSION                  "1.1.0"

#define ALL_HUB_PORTS   ((1 << UHUB_MAX_PORTS) - 1)

#define POWER_KEEP      (-1)
#define POWER_OFF       0
#define POWER_ON        1
#define POWER_CYCLE     2
#define POWER_TOGGLE    3
#define POWER_FLASH     4

typedef struct {
    char   vendor[16];
    char   searchhub[64];
    char   search[64];
    char   location[32];
    int    level;
    int    ports;
    int    action;
    double delay;
    int    repeat;
    int    wait;
    bool   reset;
    bool   force;
} opts_t;

static void opts_default(opts_t *o)
{
    memset(o, 0, sizeof(*o));
    o->ports = ALL_HUB_PORTS;
    o->action = POWER_KEEP;
    o->delay = 2;
    o->repeat = 1;
    o->wait = 20;
}

static void print_usage(void)
{
    printf(
        "uhubctl: utility to control USB port power for smart hubs.\n"
        "Usage: uhubctl [options]\n"
        "Without options, show status for all smart hubs.\n"
        "\n"
        "Options [defaults in brackets]:\n"
        "--action,   -a - action to off/on/cycle/toggle/flash (0/1/2/3/4) for affected ports.\n"
        "--ports,    -p - ports to operate on    [all hub ports].\n"
        "--location, -l - limit hub by location  [all smart hubs].\n"
        "--level     -L - limit hub by location level (e.g. a-b.c is level 3).\n"
        "--vendor,   -n - limit hub by vendor id [any] (partial ok).\n"
        "--searchhub,-H - limit hub by description.\n"
        "--search,   -s - limit hub by attached device description.\n"
        "--delay,    -d - delay for cycle/flash action [2 sec].\n"
        "--repeat,   -r - repeat power off count [1] (some devices need it to turn off).\n"
        "--exact,    -e - exact location (no USB3 duality handling; always on here).\n"
        "--force,    -f - force operation even on unsupported hubs.\n"
        "--nodesc,   -N - do not query device description (accepted, no effect).\n"
        "--reset,    -R - reset hub after each power-on action, causing all devices to reassociate.\n"
        "--wait,     -w - wait before repeat power off [20 ms].\n"
        "--version,  -v - print program version.\n"
        "--help,     -h - print this text.\n"
        "\n"
        "ESP32-S3: hubs on the USB OTG port, location 1-1 for the first one, 1-1.N behind it.\n"
        "version: %s (uhubctl %s compatible)\n",
        FW_VERSION, UHUBCTL_UPSTREAM_VERSION);
}

/* "1,3-5,11-13" -> bitmap. Returns -1 on a bad spec. */
static int ports2bitmap(const char *portlist)
{
    int ports = 0;
    const char *pos = portlist;
    while (pos && *pos) {
        char buf[8] = {0};
        const char *comma = strchr(pos, ',');
        size_t len = comma ? (size_t)(comma - pos) : strlen(pos);
        if (len >= sizeof(buf)) {
            len = sizeof(buf) - 1;
        }
        memcpy(buf, pos, len);
        pos = comma ? comma + 1 : NULL;

        int a = atoi(buf);
        char *dash = strchr(buf, '-');
        int b = dash ? atoi(dash + 1) : a;
        if (a > b) {
            printf("Bad port spec %d-%d, first port must be less than last\n", a, b);
            return -1;
        }
        if (a <= 0 || a > UHUB_MAX_PORTS || b <= 0 || b > UHUB_MAX_PORTS) {
            printf("Bad port spec %d-%d, port numbers must be from 1 to %d\n", a, b, UHUB_MAX_PORTS);
            return -1;
        }
        for (int i = a; i <= b; i++) {
            ports |= 1 << (i - 1);
        }
    }
    return ports;
}

static int parse_action(const char *s)
{
    static const char *names[] = {"off", "on", "cycle", "toggle", "flash"};
    for (int i = 0; i < 5; i++) {
        char num[2] = {(char)('0' + i), 0};
        if (!strcasecmp(s, names[i]) || !strcmp(s, num)) {
            return i;
        }
    }
    return POWER_KEEP;  /* uhubctl ignores unknown actions too */
}

typedef struct {
    const char *long_name;
    char short_name;
    bool has_arg;
} optdef_t;

static const optdef_t s_optdefs[] = {
    {"location",  'l', true},
    {"level",     'L', true},
    {"vendor",    'n', true},
    {"search",    's', true},
    {"searchhub", 'H', true},
    {"ports",     'p', true},
    {"action",    'a', true},
    {"delay",     'd', true},
    {"repeat",    'r', true},
    {"wait",      'w', true},
    {"exact",     'e', false},
    {"force",     'f', false},
    {"nodesc",    'N', false},
    {"reset",     'R', false},
    {"version",   'v', false},
    {"help",      'h', false},
};

static const optdef_t *find_short(char c)
{
    for (size_t i = 0; i < sizeof(s_optdefs) / sizeof(s_optdefs[0]); i++) {
        if (s_optdefs[i].short_name == c) {
            return &s_optdefs[i];
        }
    }
    return NULL;
}

static const optdef_t *find_long(const char *name, size_t len)
{
    for (size_t i = 0; i < sizeof(s_optdefs) / sizeof(s_optdefs[0]); i++) {
        if (strlen(s_optdefs[i].long_name) == len && !strncmp(s_optdefs[i].long_name, name, len)) {
            return &s_optdefs[i];
        }
    }
    return NULL;
}

/* Returns 0 to run, 1 if done (help/version), -1 on error. */
static int apply_opt(opts_t *o, char c, const char *arg)
{
    switch (c) {
    case 'l': snprintf(o->location, sizeof(o->location), "%s", arg); break;
    case 'L': o->level = atoi(arg); break;
    case 'n': snprintf(o->vendor, sizeof(o->vendor), "%s", arg); break;
    case 'H': snprintf(o->searchhub, sizeof(o->searchhub), "%s", arg); break;
    case 's': snprintf(o->search, sizeof(o->search), "%s", arg); break;
    case 'p':
        if (strcasecmp(arg, "all") && arg[0]) {
            int p = ports2bitmap(arg);
            if (p < 0) {
                return -1;
            }
            o->ports = p;
        }
        break;
    case 'a': o->action = parse_action(arg); break;
    case 'd': o->delay = atof(arg); break;
    case 'r': o->repeat = atoi(arg); break;
    case 'w': o->wait = atoi(arg); break;
    case 'e': break;
    case 'N': break;
    case 'f': o->force = true; break;
    case 'R': o->reset = true; break;
    case 'v': printf("%s (uhubctl %s compatible)\n", FW_VERSION, UHUBCTL_UPSTREAM_VERSION); return 1;
    case 'h': print_usage(); return 1;
    }
    return 0;
}

/* getopt_long-like parsing: -a on, -aon, --action on, --action=on, bundled flags (-fR). */
static int parse_args(int argc, char **argv, opts_t *o)
{
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        if (a[0] != '-' || a[1] == 0) {
            printf("Invalid command line syntax!\nRun with -h to get usage info.\n");
            return -1;
        }
        if (a[1] == '-') {
            const char *name = a + 2;
            const char *eq = strchr(name, '=');
            const optdef_t *d = find_long(name, eq ? (size_t)(eq - name) : strlen(name));
            if (!d) {
                printf("unrecognized option '%s'\nRun with -h to get usage info.\n", a);
                return -1;
            }
            const char *arg = NULL;
            if (d->has_arg) {
                if (eq) {
                    arg = eq + 1;
                } else if (i + 1 < argc) {
                    arg = argv[++i];
                } else {
                    printf("option '--%s' requires an argument\n", d->long_name);
                    return -1;
                }
            }
            int rc = apply_opt(o, d->short_name, arg);
            if (rc) {
                return rc;
            }
            continue;
        }
        for (const char *p = a + 1; *p; p++) {
            const optdef_t *d = find_short(*p);
            if (!d) {
                printf("invalid option -- '%c'\nRun with -h to get usage info.\n", *p);
                return -1;
            }
            const char *arg = NULL;
            if (d->has_arg) {
                if (p[1]) {
                    arg = p + 1;
                } else if (i + 1 < argc) {
                    arg = argv[++i];
                } else {
                    printf("option requires an argument -- '%c'\n", *p);
                    return -1;
                }
            }
            int rc = apply_opt(o, *p, arg);
            if (rc) {
                return rc;
            }
            if (arg) {
                break;
            }
        }
    }
    return 0;
}

static uhub_dev_t *s_devs;     /* snapshot of attached devices, refreshed per command */
static int s_ndevs;

static void refresh_devices(void)
{
    s_ndevs = uhub_list(s_devs, UHUB_MAX_DEVS);
}

static const uhub_dev_t *device_on_port(const uhub_dev_t *hub, int port)
{
    for (int i = 0; i < s_ndevs; i++) {
        if (s_devs[i].parent_addr == hub->addr && s_devs[i].parent_port == port) {
            return &s_devs[i];
        }
    }
    return NULL;
}

static void print_port_status(const uhub_dev_t *hub, int portmask)
{
    for (int port = 1; port <= hub->nports; port++) {
        if (portmask > 0 && (portmask & (1 << (port - 1))) == 0) {
            continue;
        }
        uint16_t st;
        esp_err_t err = uhub_get_port_status(hub->addr, port, &st, NULL);
        if (err != ESP_OK) {
            printf("cannot read port %d status, %s\n", port, esp_err_to_name(err));
            break;
        }
        printf("  Port %d: %04x", port, st);
        if (st == 0) {
            printf(" off");
        } else {
            if (st & USB_PORT_STAT_POWER)       printf(" power");
            if (st & USB_PORT_STAT_INDICATOR)   printf(" indicator");
            if (st & USB_PORT_STAT_TEST)        printf(" test");
            if (st & USB_PORT_STAT_HIGH_SPEED)  printf(" highspeed");
            if (st & USB_PORT_STAT_LOW_SPEED)   printf(" lowspeed");
            if (st & USB_PORT_STAT_SUSPEND)     printf(" suspend");
        }
        if (st & USB_PORT_STAT_RESET)       printf(" reset");
        if (st & USB_PORT_STAT_OVERCURRENT) printf(" oc");
        if (st & USB_PORT_STAT_ENABLE)      printf(" enable");
        if (st & USB_PORT_STAT_CONNECTION)  printf(" connect");
        if (st & USB_PORT_STAT_CONNECTION) {
            const uhub_dev_t *d = device_on_port(hub, port);
            if (d) {
                printf(" [%s]", d->description);
            }
        }
        printf("\n");
    }
}

/* Same filters as uhubctl's usb_find_hubs(). Returns the port mask to use, 0 if not actionable. */
static int hub_actionable_ports(const uhub_dev_t *hub, const opts_t *o)
{
    int ports = o->ports;
    if (o->search[0]) {
        bool found = false;
        for (int port = 1; port <= hub->nports && !found; port++) {
            const uhub_dev_t *d = device_on_port(hub, port);
            if (d && strstr(d->description, o->search)) {
                ports &= 1 << (port - 1);
                found = true;
            }
        }
        if (!found) {
            return 0;
        }
    }
    if (o->searchhub[0] && strstr(hub->description, o->searchhub) == NULL) {
        return 0;
    }
    if (o->location[0] && strcasecmp(o->location, hub->location)) {
        return 0;
    }
    if (o->level > 0 && o->level != hub->level) {
        return 0;
    }
    if (o->vendor[0] && strncasecmp(o->vendor, hub->vendor, strlen(o->vendor))) {
        return 0;
    }
    return ports;
}

static void sleep_ms(int ms)
{
    if (ms > 0) {
        vTaskDelay(pdMS_TO_TICKS(ms));
    }
}

static void set_port_power(const uhub_dev_t *hub, int port, bool on, const opts_t *o)
{
    int repeat = on ? 1 : o->repeat;
    while (repeat-- > 0) {
        esp_err_t err = uhub_set_port_power(hub->addr, port, on);
        if (err != ESP_OK) {
            printf("Failed to control port %d power: %s\n", port, esp_err_to_name(err));
        }
        if (repeat > 0) {
            sleep_ms(o->wait);
        }
    }
}

static int run(const opts_t *o)
{
    uhub_rescan();
    refresh_devices();

    /* Smart hubs that pass the filters, with the port mask for each. */
    int hub_idx[UHUB_MAX_DEVS];
    int hub_ports[UHUB_MAX_DEVS];
    int nhubs = 0;
    for (int i = 0; i < s_ndevs; i++) {
        const uhub_dev_t *h = &s_devs[i];
        if (!h->is_hub || (h->lpsm != UHUB_LPSM_PPPS && !o->force)) {
            continue;
        }
        int ports = hub_actionable_ports(h, o);
        if (ports) {
            hub_idx[nhubs] = i;
            hub_ports[nhubs] = ports;
            nhubs++;
        }
    }
    if (nhubs == 0) {
        bool any_hub = false;
        for (int i = 0; i < s_ndevs; i++) {
            any_hub |= s_devs[i].is_hub;
        }
        if (s_ndevs > 0 && !any_hub) {
            printf("Device on the USB port is not a hub: %s\n", s_devs[0].description);
        } else if (any_hub && !o->force) {
            printf("(hubs without per-port power switching are hidden, use -f to show them)\n");
        }
        printf("No compatible devices detected%s%s!\nRun with -h to get usage info.\n",
               o->location[0] ? " at location " : "", o->location);
        return 1;
    }
    if (nhubs > 1 && o->action != POWER_KEEP) {
        printf("Error: changing port state for multiple hubs at once is not supported.\n"
               "Use -l to limit operation to one hub!\n");
        return 1;
    }

    for (int k = 0; k < 2; k++) {   /* k=0: power off pass, k=1: power on pass */
        if (k == 0 && o->action == POWER_ON)     continue;
        if (k == 1 && o->action == POWER_OFF)    continue;
        if (k == 1 && o->action == POWER_KEEP)   continue;
        if (k == 1 && o->action == POWER_TOGGLE) continue;

        for (int h = 0; h < nhubs; h++) {
            uhub_dev_t hub = s_devs[hub_idx[h]];
            printf("Current status for hub %s [%s]\n", hub.location, hub.description);
            print_port_status(&hub, hub_ports[h]);
            if (o->action == POWER_KEEP) {
                continue;
            }

            int ports = ((1 << hub.nports) - 1) & hub_ports[h];
            int should_be_on = k;
            if (o->action == POWER_FLASH) {
                should_be_on = !should_be_on;
            }
            for (int port = 1; port <= hub.nports; port++) {
                if (!((1 << (port - 1)) & ports)) {
                    continue;
                }
                uint16_t st = 0;
                if (uhub_get_port_status(hub.addr, port, &st, NULL) != ESP_OK) {
                    continue;
                }
                int is_on = (st & USB_PORT_STAT_POWER) != 0;
                if (o->action == POWER_TOGGLE) {
                    should_be_on = !is_on;
                }
                if (is_on != should_be_on) {
                    set_port_power(&hub, port, should_be_on, o);
                }
            }
            printf("Sent power %s request\n", should_be_on ? "on" : "off");
            printf("New status for hub %s [%s]\n", hub.location, hub.description);
            print_port_status(&hub, hub_ports[h]);
            uhub_save_power_state(hub.addr);

            if (k == 1 && o->reset) {
                printf("Resetting hub...\n");
                esp_err_t err = uhub_reset(hub.addr);
                if (err != ESP_OK) {
                    printf("Reset failed! (%s)\n", esp_err_to_name(err));
                    return 1;
                }
                printf("Reset successful!\n");
                refresh_devices();
            }
        }
        if (k == 0 && (o->action == POWER_CYCLE || o->action == POWER_FLASH)) {
            sleep_ms((int)(o->delay * 1000));
        }
    }
    return 0;
}

static int cmd_uhubctl(int argc, char **argv)
{
    opts_t o;
    opts_default(&o);
    int rc = parse_args(argc, argv, &o);
    if (rc) {
        return rc < 0 ? 1 : 0;
    }
    if (s_devs == NULL) {
        s_devs = calloc(UHUB_MAX_DEVS, sizeof(uhub_dev_t));
        if (s_devs == NULL) {
            printf("Out of memory\n");
            return 1;
        }
    }
    /* Keep the device tree stable for the whole command (the bus task waits). */
    uhub_lock();
    rc = run(&o);
    uhub_unlock();
    return rc;
}

void uhubctl_register_commands(void)
{
    const esp_console_cmd_t cmd = {
        .command = "uhubctl",
        .help = "Control USB hub port power (same options as uhubctl, run 'uhubctl -h')",
        .hint = "[-a off|on|cycle|toggle|flash] [-p ports] [-l location] [-s text] [-d sec] [-R] [-f]",
        .func = cmd_uhubctl,
    };
    ESP_ERROR_CHECK(esp_console_cmd_register(&cmd));
}
