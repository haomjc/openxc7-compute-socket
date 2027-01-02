#include <stdint.h>

#define MMIO_BASE          0x80000000u
#define UART_TXDATA        (*(volatile uint32_t *)(MMIO_BASE + 0x0000u))
#define UART_RXDATA        (*(volatile uint32_t *)(MMIO_BASE + 0x0004u))
#define UART_STATUS        (*(volatile uint32_t *)(MMIO_BASE + 0x0008u))
#define SYS_CTRL           (*(volatile uint32_t *)(MMIO_BASE + 0x0010u))
#define SYS_RESULT0        (*(volatile uint32_t *)(MMIO_BASE + 0x0014u))
#define SYS_RESULT1        (*(volatile uint32_t *)(MMIO_BASE + 0x0018u))
#define SYS_SCRATCH        (*(volatile uint32_t *)(MMIO_BASE + 0x001Cu))
#define CLINT_MTIME_LO     (*(volatile uint32_t *)(MMIO_BASE + 0x1008u))
#define CLINT_MTIME_HI     (*(volatile uint32_t *)(MMIO_BASE + 0x100Cu))

#define TEST_BASE          0x00002000u
#define RESULT_DDR_ADDR    (*(volatile uint32_t *)0x00003000u)

#define EXPECTED_MAILBOX   0x12345678u
#define CHECKSUM_SEED      0xC0DE5632u

static inline void vex_dcache_flush(void)
{
    /* Standard fence + VexRiscv full D-cache invalidate/flush (rs1 = x0) */
    __asm__ volatile ("fence iorw, iorw" ::: "memory");
    __asm__ volatile (".word 0x0000500F" ::: "memory");
    __asm__ volatile ("fence iorw, iorw" ::: "memory");
}

static inline uint64_t read_mtime(void)
{
    uint32_t hi0, lo, hi1;
    do {
        hi0 = CLINT_MTIME_HI;
        lo  = CLINT_MTIME_LO;
        hi1 = CLINT_MTIME_HI;
    } while (hi0 != hi1);
    return ((uint64_t)hi1 << 32) | (uint64_t)lo;
}

static inline void uart_putc(char c)
{
    /* UART_STATUS[7] == tx_full */
    while ((UART_STATUS & (1u << 7)) != 0u) {
    }
    UART_TXDATA = (uint32_t)(uint8_t)c;
}

static void uart_puts(const char *s)
{
    while (*s != '\0') {
        uart_putc(*s++);
    }
}

static inline uint32_t rotl32(uint32_t x, uint32_t r)
{
    return (x << r) | (x >> (32u - r));
}

int main(void)
{
    uint32_t err = 0u;
    uint64_t t0 = read_mtime();

    /* 1. Verify Host -> CPU mailbox */
    uint32_t mb_val = SYS_SCRATCH;
    if (mb_val != EXPECTED_MAILBOX) {
        err = 1u;
    }

    /* 2. Exercise SB/SH/SW across 4x 64B lines (0x2000..0x20FF) */
    volatile uint8_t  *bptr = (volatile uint8_t  *)(TEST_BASE + 0x00u);
    volatile uint16_t *hptr = (volatile uint16_t *)(TEST_BASE + 0x40u);
    volatile uint32_t *wptr = (volatile uint32_t *)(TEST_BASE + 0x80u);
    volatile uint32_t *mptr = (volatile uint32_t *)(TEST_BASE + 0xC0u);
    volatile uint8_t  *mbp  = (volatile uint8_t  *)(TEST_BASE + 0xC0u);
    volatile uint16_t *mhp  = (volatile uint16_t *)(TEST_BASE + 0xC0u);

    for (uint32_t i = 0u; i < 64u; i++) {
        bptr[i] = (uint8_t)((i * 37u + 0x5Au) & 0xFFu);
    }
    for (uint32_t i = 0u; i < 32u; i++) {
        hptr[i] = (uint16_t)((0xA100u + i * 0x0111u) & 0xFFFFu);
    }
    for (uint32_t i = 0u; i < 16u; i++) {
        wptr[i] = 0x52320000u ^ (i * 0x01030507u);
    }
    for (uint32_t i = 0u; i < 16u; i++) {
        mptr[i] = 0x11223344u + i * 0x04030201u;
    }
    for (uint32_t i = 0u; i < 16u; i++) {
        mbp[i * 4u + 1u] = (uint8_t)((0xE0u ^ i) & 0xFFu);
        mhp[i * 2u + 1u] = (uint16_t)((0xBEE0u + i) & 0xFFFFu);
    }

    /* Flush VexRiscv D-cache and bridge line to force DDR3 round-trip on readback */
    vex_dcache_flush();
    SYS_CTRL = 0x4u; /* WB_FLUSH_REQ */
    while ((SYS_CTRL & 0x6u) != 0u) {
    }

    /* Verify LB/LBU/LH/LHU/LW across all 4 lines and build memory digest */
    for (uint32_t i = 0u; i < 64u; i++) {
        uint8_t exp_u = (uint8_t)((i * 37u + 0x5Au) & 0xFFu);
        int8_t  exp_s = (int8_t)exp_u;
        volatile int8_t *sbptr = (volatile int8_t *)(TEST_BASE + 0x00u);
        if ((int32_t)sbptr[i] != (int32_t)exp_s) {
            err = 1u;
        }
    }
    for (uint32_t i = 0u; i < 32u; i++) {
        uint16_t exp_u = (uint16_t)((0xA100u + i * 0x0111u) & 0xFFFFu);
        int16_t  exp_s = (int16_t)exp_u;
        volatile int16_t *shptr = (volatile int16_t *)(TEST_BASE + 0x40u);
        if ((int32_t)shptr[i] != (int32_t)exp_s) {
            err = 1u;
        }
    }
    for (uint32_t i = 0u; i < 16u; i++) {
        uint32_t exp_w = 0x52320000u ^ (i * 0x01030507u);
        if (wptr[i] != exp_w) {
            err = 1u;
        }
    }
    for (uint32_t i = 0u; i < 16u; i++) {
        uint32_t base_w = 0x11223344u + i * 0x04030201u;
        uint32_t b1     = (0xE0u ^ i) & 0xFFu;
        uint32_t h1     = (0xBEE0u + i) & 0xFFFFu;
        uint32_t exp_w  = (h1 << 16) | (b1 << 8) | (base_w & 0xFFu);
        if (mptr[i] != exp_w) {
            err = 1u;
        }
    }

    /* Fold all 64 words of 0x2000..0x20FF into mem_digest */
    volatile uint32_t *allw = (volatile uint32_t *)TEST_BASE;
    uint32_t mem_digest = 0x9E3779B9u;
    for (uint32_t i = 0u; i < 64u; i++) {
        mem_digest = rotl32(mem_digest ^ allw[i], 5u) + 0x7F4A7C15u;
    }

    /* 3. Exercise RV32M MUL/DIV/REM (volatile prevents constant folding) */
    volatile uint32_t ma = 0x00012345u;
    volatile uint32_t mb = 0x00006789u;
    volatile uint32_t md = 0x00000137u;
    uint32_t prod = ma * mb;
    uint32_t quot = prod / md;
    uint32_t rem  = prod % md;
    if ((quot * md + rem) != prod) {
        err = 1u;
    }

    uint64_t t1 = read_mtime();
    if (t1 <= t0) {
        err = 1u;
    }

    /* Optional non-blocking drain of RX FIFO (leaves firmware usable standalone) */
    while ((UART_STATUS & 0x7F00u) != 0u) {
        volatile uint32_t rxv = UART_RXDATA;
        (void)rxv;
    }

    /* 4. Write deterministic checksum to DDR3 0x3000 and SYS_RESULT0; delta to SYS_RESULT1 */
    uint32_t checksum = CHECKSUM_SEED ^ mb_val ^ mem_digest ^ prod ^ quot ^ rem;
    RESULT_DDR_ADDR = checksum;
    SYS_RESULT0     = checksum;
    SYS_RESULT1     = (uint32_t)(t1 - t0);

    /* 5. Emit UART banner */
    uart_puts("HELLO YPCB RV32 OK\n");

    /* 6. Flush CPU D-cache and WB bridge, wait for clean idle, then signal DONE (and ERR if any) */
    vex_dcache_flush();
    SYS_CTRL = 0x4u; /* WB_FLUSH_REQ */
    while ((SYS_CTRL & 0x6u) != 0u) {
    }
    SYS_CTRL = err ? 0x3u : 0x1u; /* SET_DONE (| SET_ERR) */

    return (int)err;
}
