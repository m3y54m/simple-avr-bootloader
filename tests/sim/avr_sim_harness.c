/**
 * @file avr_sim_harness.c
 * @brief Runs AVR firmware images in simavr so the bootloader can be tested without hardware.
 *
 * Simulates an ATmega328P (16 MHz) with Intel HEX images loaded into flash. UART0 is bridged to the
 * process's stdin/stdout (raw bytes), which works the same on Linux, macOS and Windows. Events go to
 * stderr; on exit a JSON report and a dump of the whole flash are written.
 *
 *   avr_sim_harness --report r.json --flash-dump flash.bin [--idle-ms N] [--corrupt-rx-byte N] image.hex...
 *
 * The simulation ends when the host closes stdin (after --idle-ms more simulated milliseconds) or on SIGTERM.
 *
 * simavr 1.8 does not model two things the bootloader relies on; this harness emulates them:
 *  - the BOOTRST fuse: every reset starts at the boot section (reset vector = BOOT_START);
 *  - IVSEL: while MCUCR.IVSEL is set, interrupts use the vector table in the boot section.
 */
#define _GNU_SOURCE
#include <inttypes.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

#include "avr_ioport.h"
#include "avr_uart.h"
#include "sim_avr.h"
#include "sim_hex.h"
#include "sim_time.h"

#define BOOT_START 0x7800
#define VECTORS_END 0x68 // 26 vectors * 4 bytes on the ATmega328P
#define MCUCR_ADDR 0x55
#define IVSEL_MASK 0x02
#define MAX_PHASES 64
#define RX_DELAY_MS 20.0   // in each phase, let the firmware initialise its UART before delivering bytes
#define RX_PERIOD_US 300.0 // one byte per 300 us of simulated time, a little slower than 57600 baud

typedef struct
{
    const char* region;
    double      start_ms;
    unsigned    led_toggles;
    double      led_interval_sum_ms;
    double      led_last_ms;
} phase_t;

static avr_t* avr;
static FILE*  uart_out; // private copy of the original stdout: simavr's own messages must not mix into UART data
static volatile sig_atomic_t stop;

static pthread_mutex_t rx_lock = PTHREAD_MUTEX_INITIALIZER;
static uint8_t         rx_queue[1 << 16];
static unsigned        rx_head, rx_tail;
static volatile int    host_eof;
static avr_irq_t*      uart_in;
static long            corrupt_rx_byte = -1;

static uint64_t      base_cycles, last_cycle;
static unsigned      resets;
static uint32_t      led_level; // last PB5 level; ignores DDRB writes that raise the pin event without changing it
static unsigned long uart_rx_bytes, uart_tx_bytes;
static phase_t       phases[MAX_PHASES];
static int           phase_count;

static double now_ms(void)
{
    return (double)avr_cycles_to_nsec(avr, base_cycles + avr->cycle) / 1e6;
}

static const char* region(void)
{
    return avr->pc >= BOOT_START ? "bootloader" : "application";
}

static void on_signal(int sig)
{
    (void)sig;
    stop = 1;
}

// Reads the host's bytes (blocking) on a helper thread, because pipes cannot be polled portably.
static void* reader_thread(void* arg)
{
    (void)arg;
    uint8_t buf[256];
    ssize_t n;
    while ((n = read(0, buf, sizeof buf)) > 0)
    {
        pthread_mutex_lock(&rx_lock);
        for (ssize_t i = 0; i < n; i++)
        {
            if (rx_tail - rx_head < sizeof rx_queue)
            {
                rx_queue[rx_tail++ % sizeof rx_queue] = buf[i];
            }
        }
        pthread_mutex_unlock(&rx_lock);
    }
    host_eof = 1;
    return NULL;
}

static int rx_pending(void)
{
    pthread_mutex_lock(&rx_lock);
    int pending = rx_head != rx_tail;
    pthread_mutex_unlock(&rx_lock);
    return pending;
}

static avr_cycle_count_t inject_rx_byte(avr_t* a, avr_cycle_count_t when, void* param)
{
    (void)param;
    if (phase_count > 0 && now_ms() - phases[phase_count - 1].start_ms >= RX_DELAY_MS)
    {
        pthread_mutex_lock(&rx_lock);
        if (rx_head != rx_tail)
        {
            uint8_t byte = rx_queue[rx_head++ % sizeof rx_queue];
            pthread_mutex_unlock(&rx_lock);
            if ((long)uart_rx_bytes == corrupt_rx_byte)
            {
                byte ^= 0x01; // simulate a bit error on the line
                fprintf(stderr, "[%9.3f ms] corrupted host byte #%lu\n", now_ms(), uart_rx_bytes);
            }
            uart_rx_bytes++;
            avr_raise_irq(uart_in, byte);
        }
        else
        {
            pthread_mutex_unlock(&rx_lock);
        }
    }
    return when + avr_usec_to_cycles(a, (uint32_t)RX_PERIOD_US);
}

static void on_uart_tx(avr_irq_t* irq, uint32_t value, void* param)
{
    (void)irq;
    (void)param;
    fputc((int)(value & 0xFF), uart_out);
    fflush(uart_out);
    uart_tx_bytes++;
}

static void on_led(avr_irq_t* irq, uint32_t value, void* param)
{
    (void)irq;
    (void)param;
    if (phase_count == 0 || (value & 1) == led_level)
    {
        return;
    }
    led_level  = value & 1;
    phase_t* p = &phases[phase_count - 1];
    double   t = now_ms();
    if (p->led_toggles++ > 0)
    {
        p->led_interval_sum_ms += t - p->led_last_ms;
    }
    p->led_last_ms = t;
}

static void write_report(const char* path, int crashed)
{
    FILE* f = fopen(path, "w");
    if (!f)
    {
        perror("report");
        return;
    }
    fprintf(f, "{\n  \"crashed\": %s,\n  \"final_pc\": %u,\n  \"sim_ms\": %.3f,\n  \"resets\": %u,\n",
            crashed ? "true" : "false", (unsigned)avr->pc, now_ms(), resets);
    fprintf(f, "  \"uart_rx_bytes\": %lu,\n  \"uart_tx_bytes\": %lu,\n  \"phases\": [\n", uart_rx_bytes, uart_tx_bytes);
    for (int i = 0; i < phase_count; i++)
    {
        const phase_t* p = &phases[i];
        fprintf(f,
                "    {\"region\": \"%s\", \"start_ms\": %.3f, \"led_toggles\": %u, \"led_half_period_ms\": ", p->region,
                p->start_ms, p->led_toggles);
        if (p->led_toggles > 1)
        {
            fprintf(f, "%.3f", p->led_interval_sum_ms / (p->led_toggles - 1));
        }
        else
        {
            fprintf(f, "null");
        }
        fprintf(f, "}%s\n", i + 1 < phase_count ? "," : "");
    }
    fprintf(f, "  ]\n}\n");
    fclose(f);
}

int main(int argc, char** argv)
{
    const char *report_path = NULL, *dump_path = NULL;
    double      idle_ms = 0;
    const char* images[32];
    int         image_count = 0;

    for (int i = 1; i < argc; i++)
    {
        if (!strcmp(argv[i], "--report") && i + 1 < argc)
            report_path = argv[++i];
        else if (!strcmp(argv[i], "--flash-dump") && i + 1 < argc)
            dump_path = argv[++i];
        else if (!strcmp(argv[i], "--idle-ms") && i + 1 < argc)
            idle_ms = atof(argv[++i]);
        else if (!strcmp(argv[i], "--corrupt-rx-byte") && i + 1 < argc)
            corrupt_rx_byte = atol(argv[++i]);
        else if (argv[i][0] != '-' && image_count < 32)
            images[image_count++] = argv[i];
        else
        {
            fprintf(stderr,
                    "usage: %s --report FILE --flash-dump FILE [--idle-ms N] [--corrupt-rx-byte N] image.hex...\n",
                    argv[0]);
            return 2;
        }
    }
    if (!report_path || !dump_path || image_count == 0)
    {
        fprintf(stderr, "error: --report, --flash-dump and at least one image are required\n");
        return 2;
    }

    // UART bytes go to the original stdout; anything else that writes to stdout (simavr logs) goes to stderr.
    int uart_fd = dup(1);
    dup2(2, 1);
#ifdef _WIN32
    _setmode(0, _O_BINARY);
    _setmode(uart_fd, _O_BINARY);
#endif
    uart_out = fdopen(uart_fd, "wb");

    avr = avr_make_mcu_by_name("atmega328p");
    if (!avr)
    {
        return 1;
    }
    avr_init(avr);
    avr->frequency = 16000000;
    avr->log       = LOG_ERROR;

    for (int i = 0; i < image_count; i++)
    {
        uint32_t size, start;
        uint8_t* data = read_ihex_file(images[i], &size, &start);
        if (!data)
        {
            fprintf(stderr, "error: cannot read %s\n", images[i]);
            return 1;
        }
        avr_loadcode(avr, data, size, start);
        fprintf(stderr, "loaded %s: %u bytes at 0x%04X\n", images[i], size, start);
        free(data);
    }

    avr->reset_pc = BOOT_START; // BOOTRST=0
    avr_reset(avr);

    // simavr's UART would otherwise echo every transmitted byte to its own console.
    uint32_t uart_flags = 0;
    avr_ioctl(avr, AVR_IOCTL_UART_GET_FLAGS('0'), &uart_flags);
    uart_flags &= ~AVR_UART_FLAG_STDIO;
    avr_ioctl(avr, AVR_IOCTL_UART_SET_FLAGS('0'), &uart_flags);

    uart_in = avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_INPUT);
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_OUTPUT), on_uart_tx, NULL);
    avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('B'), 5), on_led, NULL);
    avr_cycle_timer_register(avr, avr_usec_to_cycles(avr, (uint32_t)RX_PERIOD_US), inject_rx_byte, NULL);

    signal(SIGTERM, on_signal);
    signal(SIGINT, on_signal);

    pthread_t reader;
    pthread_create(&reader, NULL, reader_thread, NULL);
    pthread_detach(reader);

    const char* current    = "";
    double      stop_at_ms = -1;
    int         crashed    = 0;

    while (!stop)
    {
        avr_run(avr);

        if (avr->cycle < last_cycle)
        {
            // A reset restarts the cycle counter and clears all cycle timers.
            base_cycles += last_cycle;
            resets++;
            led_level = 0;
            avr_cycle_timer_register(avr, avr_usec_to_cycles(avr, (uint32_t)RX_PERIOD_US), inject_rx_byte, NULL);
        }
        last_cycle = avr->cycle;

        if ((avr->data[MCUCR_ADDR] & IVSEL_MASK) && avr->pc < VECTORS_END && avr->pc != 0)
        {
            avr->pc += BOOT_START;
        }

        const char* now = region();
        if (now != current && phase_count < MAX_PHASES)
        {
            current             = now;
            phases[phase_count] = (phase_t){.region = now, .start_ms = now_ms()};
            phase_count++;
            fprintf(stderr, "[%9.3f ms] CPU executing in %s (PC=0x%04X)\n", now_ms(), now, (unsigned)avr->pc);
        }

        if (avr->state == cpu_Crashed || avr->state == cpu_Done)
        {
            crashed = avr->state == cpu_Crashed;
            break;
        }
        if (stop_at_ms < 0 && host_eof && !rx_pending())
        {
            stop_at_ms = now_ms() + idle_ms;
        }
        if (stop_at_ms >= 0 && now_ms() >= stop_at_ms)
        {
            break;
        }
    }

    FILE* f = fopen(dump_path, "wb");
    if (!f)
    {
        perror("flash dump");
        return 1;
    }
    fwrite(avr->flash, 1, avr->flashend + 1, f);
    fclose(f);
    write_report(report_path, crashed);
    return 0;
}
