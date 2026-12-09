/*
 * pwm_idle_mute.c - Ultra-lightweight GPIO 18 PWM0 idle-mute daemon for
 * Raspberry Pi Zero 2 W + HW-104 (PAM8403) mono speaker.
 *
 * Keeps GPIO 18 pulled LOW (0V) whenever Bluetooth TWS is active OR when all
 * ALSA playback subdevices on card 0 have been closed for IDLE_TIMEOUT_MS,
 * eliminating PWM carrier noise during idle without interfering with playback.
 */

#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#define GPIOMEM_PATH "/dev/gpiomem"
#define ASOUND_PATH  "/etc/asound.conf"
#define BLOCK_SIZE   4096

#define GPFSEL1_IDX  1   /* offset 0x04 */
#define GPCLR0_IDX   10  /* offset 0x28 */
#define GPIO_PIN     18
#define FSEL_SHIFT   24  /* (18 % 10) * 3 */
#define FSEL_OUTPUT  1u
#define FSEL_ALT5    2u

#define POLL_US      50000  /* 50 ms */
#define IDLE_TICKS   30     /* 1.5 seconds of closed ALSA state */

static volatile uint32_t *gpio_map = NULL;

static void set_gpio18_output_low(void) {
    uint32_t val = gpio_map[GPFSEL1_IDX];
    val &= ~(7u << FSEL_SHIFT);
    val |= (FSEL_OUTPUT << FSEL_SHIFT);
    gpio_map[GPFSEL1_IDX] = val;
    gpio_map[GPCLR0_IDX] = (1u << GPIO_PIN);
}

static void set_gpio18_pwm0(void) {
    uint32_t val = gpio_map[GPFSEL1_IDX];
    val &= ~(7u << FSEL_SHIFT);
    val |= (FSEL_ALT5 << FSEL_SHIFT);
    gpio_map[GPFSEL1_IDX] = val;
}

static int is_bt_audio_active(void) {
    FILE *fp = fopen(ASOUND_PATH, "r");
    char buf[512];
    size_t n;
    if (!fp) {
        return 0;
    }
    n = fread(buf, 1, sizeof(buf) - 1, fp);
    fclose(fp);
    buf[n] = '\0';
    return strstr(buf, "type bluealsa") != NULL;
}

static int is_card0_playing(void) {
    char path[64];
    char buf[32];
    for (int i = 0; i < 8; i++) {
        snprintf(path, sizeof(path), "/proc/asound/card0/pcm0p/sub%d/status", i);
        FILE *fp = fopen(path, "r");
        if (!fp) {
            continue;
        }
        size_t n = fread(buf, 1, sizeof(buf) - 1, fp);
        fclose(fp);
        buf[n] = '\0';
        if (strncmp(buf, "closed", 6) != 0) {
            return 1;
        }
    }
    return 0;
}

int main(void) {
    int fd = open(GPIOMEM_PATH, O_RDWR | O_SYNC);
    if (fd < 0) {
        perror("open /dev/gpiomem");
        return 1;
    }

    void *map = mmap(NULL, BLOCK_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (map == MAP_FAILED) {
        perror("mmap /dev/gpiomem");
        return 1;
    }
    gpio_map = (volatile uint32_t *)map;

    int is_muted = -1;
    int idle_ticks = 0;

    for (;;) {
        if (is_bt_audio_active()) {
            if (is_muted != 1) {
                set_gpio18_output_low();
                is_muted = 1;
            }
            idle_ticks = IDLE_TICKS;
        } else if (is_card0_playing()) {
            if (is_muted != 0) {
                set_gpio18_pwm0();
                is_muted = 0;
            }
            idle_ticks = 0;
        } else {
            if (idle_ticks < IDLE_TICKS) {
                idle_ticks++;
            }
            if (idle_ticks >= IDLE_TICKS && is_muted != 1) {
                set_gpio18_output_low();
                is_muted = 1;
            }
        }
        usleep(POLL_US);
    }
    return 0;
}
