/* Stands in for the radio library in QEMU: carries HCI packets as lines of hexadecimal digits over UART0,
   where client.py plays the controller and a phone. Its task uses the scheduler, queues and semaphores of
   the firmware as the real controller does. */
#include <stdbool.h>
#include <stdint.h>

typedef uint32_t u32;

struct osi {
    u32 magic, version;
    void *interrupts[5], *yield[2];
    void *(*sem_new)(u32, u32);
    void *sem_delete, *sem_take_isr, *sem_give_isr;
    int (*sem_take)(void *, u32);
    int (*sem_give)(void *);
    void *mutex[4];
    void *(*queue_new)(u32, u32);
    void *queue_delete;
    int (*queue_send)(void *, void *, u32);
    void *queue_send_isr;
    int (*queue_recv)(void *, void *, u32);
    void *queue_recv_isr;
    int (*task_new)(void (*)(void *), const char *, u32, void *, u32, void **, u32);
    void *task_delete, *in_isr, *cause;
    void *(*malloc)(u32);
    void *malloc_internal;
    void (*free)(void *);
};

struct callbacks {
    void (*sent)(void);
    int (*received)(uint8_t *, uint16_t);
};

struct packet { uint8_t *data; u32 n; };

static const struct osi *osi;
static const struct callbacks *host;
static void *queue, *started;

#define UART(r) (*(volatile u32 *)(0x60000000 + (r)))

/* Lets the main loop run every few characters: QEMU takes long for each. */
static void put(char c) {
    static u32 n;
    if (n++ % 32 == 0 || (UART(0x1c) >> 16 & 0x3ff) > 100) osi->sem_take(started, 1);
    UART(0) = c;
}

static int digit(int c) { return c <= '9' ? c - '0' : c - 'a' + 10; }

static void task(void *arg) {
    static uint8_t line[600];
    u32 n = 0;
    /* Many times 115200 baud, so that the port does not hold the firmware up. */
    UART(0x14) = 8;
    osi->sem_give(started);
    for (;;) {
        struct packet p;
        while (osi->queue_recv(queue, &p, 1)) {
            put('<');
            for (u32 i = 0; i < p.n; i++) {
                put("0123456789abcdef"[p.data[i] >> 4]);
                put("0123456789abcdef"[p.data[i] & 15]);
            }
            put('\n');
            osi->free(p.data);
            host->sent();
        }
        while (UART(0x1c) & 0x3ff) {
            int c = UART(0) & 0xff;
            if (c != '\n') {
                if (n < sizeof line) line[n++] = c;
                continue;
            }
            for (u32 i = 0; i < n / 2; i++) line[i] = digit(line[2 * i]) << 4 | digit(line[2 * i + 1]);
            if (n) host->received(line, n / 2);
            n = 0;
        }
    }
}

int btdm_osi_funcs_register(const struct osi *f) {
    osi = f;
    return f->magic != 0xfadebead;
}

int btdm_controller_init(void *config) {
    void *handle;
    queue = osi->queue_new(4, sizeof(struct packet));
    started = osi->sem_new(1, 0);
    osi->task_new(task, "bridge", 4096, 0, 23, &handle, 0);
    return !osi->sem_take(started, 1000);
}

int API_vhci_host_register_callback(const struct callbacks *c) {
    host = c;
    return 0;
}

bool API_vhci_host_check_send_available(void) { return true; }

void API_vhci_host_send_packet(uint8_t *data, uint16_t n) {
    struct packet p = {osi->malloc(n), n};
    for (u32 i = 0; i < n; i++) p.data[i] = data[i];
    osi->queue_send(queue, &p, 0xffffffff);
}

#define STUB(name, value) int name(void) { return value; }
STUB(btdm_controller_enable, 0)
STUB(btdm_controller_enable_sleep, 0)
STUB(btdm_lpclk_select_src, 1)
STUB(btdm_lpclk_set_div, 1)
STUB(btdm_sleep_clock_sync, 0)
STUB(btdm_wakeup_request, 0)
STUB(btdm_in_wakeup_requesting_set, 0)
STUB(btdm_power_state_active, 1)
STUB(coex_pti_v2, 0)
STUB(phy_init_param_set, 0)
STUB(phy_bbpll_en_usb, 0)
STUB(register_chipv7_phy, 0)
STUB(phy_wakeup_init, 0)
STUB(phy_dig_reg_backup, 0)
STUB(phy_close_rf, 0)
STUB(phy_xpd_tsens, 0)
STUB(phy_wait_freq_hw_hop_done, 0)
STUB(ble_42_adv_funcs_reset, 0)
STUB(ble_ext_adv_funcs_reset, 0)
STUB(ble_dtm_funcs_reset, 0)
STUB(ble_scan_funcs_reset, 0)
STUB(ble_ext_scan_funcs_reset, 0)
STUB(ble_enc_funcs_reset, 0)
STUB(ble_init_funcs_reset, 0)
STUB(ble_con_funcs_reset, 0)
STUB(ble_base_funcs_reset, 0)
