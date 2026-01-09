 /*
 *  @Authors:
 * Dimitrios Lillis      58598
 * Alexandros Kosmidis   58600
 * Sudoku_main_03.c
*/

#include <msp430.h>

/* Fixed-width integer types */
typedef unsigned char  uint8_t;   /* 8-bit  */
typedef unsigned int   uint16_t;  /* 16-bit */
typedef unsigned long  uint32_t;  /* 32-bit */

/* Configuration */ //Avoid macro conflict with MSP430 header
#define SUDOKU_N 9u

/* Inputs */ // According to data
#define ENABLE_PIN   BIT0    /* P1.0 enable */
#define TRIGGER_PIN  BIT7    /* P1.7 interrupt */

/* Low-power choice */ // The programm starts w\ LPM
#define LPM_BITS     LPM0_bits

/* Globals */
static uint8_t sudoku_array[SUDOKU_N][SUDOKU_N]; // saves the solution that has to be checked

static uint8_t rows_passed_check[SUDOKU_N];
static uint8_t cols_passed_check[SUDOKU_N];
static uint8_t sub_grids_passed_check[SUDOKU_N];

static volatile uint8_t g_request = 0u;  // set by ISR 

/* 
 * Approach selection
 * Set to 0u to keep the original (Approach A) implementation.
 * Set to 1u to enable the optimized (Approach B) implementation.
 */
#define USE_APPROACH_B   1u

/* Optional micro-optimizations used in Approach B */
#define B_FAST_INIT      1u   /* faster PRNG + shuffle */

/* Approach A */
struct targetSearchArea {
    uint8_t row_init; /* starting row */
    uint8_t row_fin;  /* final row */
    uint8_t col_init; /* starting column */
    uint8_t col_fin;  /* final column */
};

/* PRNG + shuffle (row init):

 * Approach A used a 32-bit LCG + modulo, which is relatively slow on MSP430.
 * For Approach B we keep deterministic pseudo-randomness but use a 16-bit LFSR
 * and a fast scaling method (no division/modulo).
 */
#if (USE_APPROACH_B && B_FAST_INIT)
static uint16_t rng16 = 0xACE1u;

/* Galois LFSR (tap polynomial 0xB400), fast on MSP430 */
static uint16_t lfsr_next16(void)
{
    uint16_t lsb = (uint16_t)(rng16 & 1u);
    rng16 >>= 1;
    if (lsb) {
        rng16 ^= 0xB400u;
    }
    return rng16;
}

/* Returns random number in [0, m-1] for small m (<= 9) without modulo */
static uint8_t rand_mod_fast(uint8_t m)
{
    uint8_t x = (uint8_t)lfsr_next16();
    return (uint8_t)(((uint16_t)x * (uint16_t)m) >> 8);
}
#else

/* Baseline LCG (Approach A) */
static uint32_t rng_state = 0x12345678u;

static uint32_t lcg_next(void)
{
    rng_state = (1103515245u * rng_state + 12345u);
    return rng_state;
}

static uint8_t rand_mod(uint8_t m)
{
    return (uint8_t)(lcg_next() % (uint32_t)m);
}
#endif

static uint8_t rand_mod_u8(uint8_t m)
{
#if (USE_APPROACH_B && B_FAST_INIT)
    return rand_mod_fast(m);
#else
    return rand_mod(m);
#endif
}

/* Sudoku init */
static void sudoku_init_valid_base(void)
{
    uint8_t r, c;
    for (r = 0u; r < 9u; r++) {
        for (c = 0u; c < 9u; c++) {
            sudoku_array[r][c] = (uint8_t)(((r * 3u + (r / 3u) + c) % 9u) + 1u);
        }
    }
}

/* Fisher-Yates shuffle of 1..9 */
static void shuffle_1_to_9(uint8_t a[9])
{
    uint8_t i;
    for (i = 0u; i < 9u; i++) {
        a[i] = (uint8_t)(i + 1u);
    }

    for (i = 8u; i > 0u; i--) {
        uint8_t j = rand_mod_u8((uint8_t)(i + 1u));
        uint8_t tmp = a[i];
        a[i] = a[j];
        a[j] = tmp;
    }
}
/* NOTE (Init strategy):
 * This initializer generates an independent random permutation {1..9} for EACH ROW.
 * Therefore:
 *  - Row criterion is ALWAYS satisfied (each row contains 1..9 exactly once).
 *  - Column and 3x3 sub-grid criteria are NOT guaranteed and will typically fail.
 *
 * This behavior is intentional for the assignment: the evaluator checks all 3 criteria,
 * and the output pins indicate which criteria passed/failed for the generated board.
 */

/* Each row gets digits 1..9 placed randomly */
static void sudoku_init_random_rows(void)
{
    uint8_t r, c;
    for (r = 0u; r < 9u; r++) {
        uint8_t row[9];
        shuffle_1_to_9(row);
        for (c = 0u; c < 9u; c++) {
            sudoku_array[r][c] = row[c];
        }
    }
}

// Each col gets digits 1..9 placed randomly 
static void sudoku_init_random_cols(void)
{
    uint8_t r, c;
    for (c = 0u; c < 9u; c++) {
        uint8_t col[9];
        shuffle_1_to_9(col);
        for (r = 0u; r < 9u; r++) {
            sudoku_array[r][c] = col[r];
        }
    }
}

static void sudoku_init_latin_square(void)
{
    uint8_t r, c;
    for (r = 0u; r < 9u; r++) {
        for (c = 0u; c < 9u; c++) {
            sudoku_array[r][c] = (uint8_t)(((r + c) % 9u) + 1u);
        }
    }
}

static void swap_cols(uint8_t c1, uint8_t c2)
{
    uint8_t r;
    for (r = 0u; r < 9u; r++) {
        uint8_t t = sudoku_array[r][c1];
        sudoku_array[r][c1] = sudoku_array[r][c2];
        sudoku_array[r][c2] = t;
    }
}


/*  Approach A: validity_check(area)  */
/* Returns 1 if the area contains exactly digits 1..9 once each, else 0 */
static uint8_t validity_check(const struct targetSearchArea *a)
{
    uint16_t mask = 0u; /* bits 0..8 correspond to digits 1..9 */
    const uint16_t FULL = 0x01FFu; /* 9 bits set */
    uint8_t r, c;

    for (r = a->row_init; r <= a->row_fin; r++) {
        for (c = a->col_init; c <= a->col_fin; c++) {
            uint8_t v = sudoku_array[r][c];
            uint16_t bit;
            if ((v < 1u) || (v > 9u)) return 0u;/* out of range */
            
            bit = (uint16_t)1u << (uint16_t)(v - 1u);
            if (mask & bit) return 0u; /* duplicate */
            mask |= bit;
            
        }
    }

    /* Must have all digits 1..9 => mask == full */
    return (mask == FULL) ? 1u : 0u;
}

static void run_checks_approach_A(void)
{
    uint8_t i;
    struct targetSearchArea area;

    /* Rows */
    for (i = 0u; i < 9u; i++) {
        area.row_init = i;  area.row_fin = i;
        area.col_init = 0u; area.col_fin = 8u;
        rows_passed_check[i] = validity_check(&area);
    }

    /* Columns */
    for (i = 0u; i < 9u; i++) {
        area.row_init = 0u; area.row_fin = 8u;
        area.col_init = i;  area.col_fin = i;
        cols_passed_check[i] = validity_check(&area);
    }

    /* 3x3 subgrids */
    for (i = 0u; i < 9u; i++) {
        uint8_t br = (uint8_t)((i / 3u) * 3u);
        uint8_t bc = (uint8_t)((i % 3u) * 3u);

        area.row_init = br;                 area.row_fin = (uint8_t)(br + 2u);
        area.col_init = bc;                 area.col_fin = (uint8_t)(bc + 2u);

        sub_grids_passed_check[i] = validity_check(&area);
    }
}


/* =====================
 * Approach B: single-pass validation
 * =====================
 * Idea: scan the whole 9x9 board once (81 cells) and build bitmasks
 * for rows, columns, and 3x3 boxes in parallel.Compared to Approach A 
 *(27 calls * 9 reads = 243 reads + call overhead),this reduces memory 
 * accesses and removes the generic "area" abstraction.
 */
#if (USE_APPROACH_B)
static void run_checks_approach_B(void)
{
    /* LUT: index=digit (0..9), value=bitmask for digits 1..9 */
    static const uint16_t BIT_LUT[10] = {
        0u,
        0x0001u, 0x0002u, 0x0004u, 0x0008u, 0x0010u,
        0x0020u, 0x0040u, 0x0080u, 0x0100u
    };
    /* LUTs to avoid divisions by 3 (which are expensive on MSP430) */
    static const uint8_t BOX_R[9] = {0u,0u,0u, 1u,1u,1u, 2u,2u,2u};
    static const uint8_t BOX_C[9] = {0u,0u,0u, 1u,1u,1u, 2u,2u,2u};

    const uint16_t FULL = 0x01FFu;

    uint16_t row_mask[9];
    uint16_t col_mask[9];
    uint16_t box_mask[9];

    uint8_t row_bad[9];
    uint8_t col_bad[9];
    uint8_t box_bad[9];

    uint8_t r, c, i;

    /* Clear */
    for (i = 0u; i < 9u; i++) {
        row_mask[i] = 0u; col_mask[i] = 0u; box_mask[i] = 0u;
        row_bad[i]  = 0u; col_bad[i]  = 0u; box_bad[i]  = 0u;
    }

    /* Single scan */
    for (r = 0u; r < 9u; r++) {
        for (c = 0u; c < 9u; c++) {
            uint8_t v = sudoku_array[r][c];
            uint8_t b = (uint8_t)(BOX_R[r] * 3u + BOX_C[c]);
            uint16_t bit;

            /* range check */
            if ((v < 1u) || (v > 9u)) {
                row_bad[r] = 1u;
                col_bad[c] = 1u;
                box_bad[b] = 1u;
                continue;
            }

            bit = BIT_LUT[v];

            /* Row */
            if (row_mask[r] & bit) { row_bad[r] = 1u; }
            else { row_mask[r] |= bit; }

            /* Column */
            if (col_mask[c] & bit) { col_bad[c] = 1u; }
            else { col_mask[c] |= bit; }

            /* Box */
            if (box_mask[b] & bit) { box_bad[b] = 1u; }
            else { box_mask[b] |= bit; }
        }
    }

    /* Finalize */
    for (i = 0u; i < 9u; i++) {
        rows_passed_check[i]      = (!row_bad[i] && (row_mask[i] == FULL)) ? 1u : 0u;
        cols_passed_check[i]      = (!col_bad[i] && (col_mask[i] == FULL)) ? 1u : 0u;
        sub_grids_passed_check[i] = (!box_bad[i] && (box_mask[i] == FULL)) ? 1u : 0u;
    }
}
#endif

/* Output mapping */
static void output_results_to_ports(void)
{
    uint8_t i;
    uint8_t rows_ok = 1u, cols_ok = 1u, boxes_ok = 1u;
    uint8_t fail_rows = 0u, fail_cols = 0u, fail_boxes = 0u;

    for (i = 0u; i < 9u; i++) {
        if (!rows_passed_check[i]) { rows_ok = 0u; fail_rows++; }
        if (!cols_passed_check[i]) { cols_ok = 0u; fail_cols++; }
        if (!sub_grids_passed_check[i]) { boxes_ok = 0u; fail_boxes++; }
    }

    /* Port2 flags */
    {
        uint8_t overall = (uint8_t)(rows_ok & cols_ok & boxes_ok);
        uint8_t p2 = 0u;
        
        if (overall) p2 |= BIT0;
        if (rows_ok) p2 |= BIT1;
        if (cols_ok) p2 |= BIT2;
        if (boxes_ok) p2 |= BIT3;

        P2OUT = p2;
        // 0x0F (0000 1111): all ой (overall+rows+cols+boxes)
        // 0x02 (0000 0010): only rows OK
        // 0x06 (0000 0110): rows+cols OK, boxes fail, overall fail
        // 0x00: nothing
    }

    /* Port3 counters: pack fail counts (low nibble rows, high nibble cols).
       If you also want subgrids, you can use another port or different packing. */
    P3OUT = (uint8_t)((fail_rows & 0x0Fu) | ((fail_cols & 0x0Fu) << 4));
}

/* GPIO setup */
static void gpio_init(void)
{
    WDTCTL = WDTPW | WDTHOLD; /* Stop watchdog */
    
    /* Force GPIO function on relevant pins */
    P1SEL  &= (uint8_t)~(ENABLE_PIN | TRIGGER_PIN);
    P2SEL   = 0u;
    P3SEL   = 0u;

    /* Outputs (for register observation) */
    P2DIR = 0xFFu;  P2OUT = 0u;
    P3DIR = 0xFFu;  P3OUT = 0u;

    /* Inputs: P1.0 enable, P1.7 interrupt */
    P1DIR &= (uint8_t)~(ENABLE_PIN | TRIGGER_PIN);

    /* Interrupt on P1.7 */
    P1IES |= TRIGGER_PIN;                 /* falling edge */
    P1IFG &= ~TRIGGER_PIN;                /* clear pending */
    P1IE  |= TRIGGER_PIN;                 /* enable interrupt */
    
}

/* ISR */
#pragma vector=PORT1_VECTOR
__interrupt void port1_isr(void)
{
  // to work, it must be P1IFG.7 = 1 the moment we enter ISR
    if (P1IFG & TRIGGER_PIN) {
        P1IFG &= (uint8_t)~TRIGGER_PIN; /* clear flag */
        g_request = 1u;/* request new cycle-->signal main */
        __bic_SR_register_on_exit(LPM_BITS); /* wake main/exit LPM on return */
    }
}

/* main */
int main(void)
{
    gpio_init();
    __enable_interrupt();

    while (1) {
        /* Enter low power until interrupt arrives */
        __bis_SR_register(LPM_BITS | GIE);

        /* After wake-up due to ISR (interrupt) */
        if (g_request) {
            g_request = 0u;

            /* Check enable pin (P1.0) */
            if (P1IN & ENABLE_PIN) {

                /* !!do not allow preemption during init+check */
                __disable_interrupt();
                
                sudoku_init_valid_base();
#if (USE_APPROACH_B)
                run_checks_approach_B();
                
#else
                run_checks_approach_A();
                
#endif

                output_results_to_ports();
                
                __enable_interrupt();
            } else {
                /* Not enabled: keep outputs cleared */
                P2OUT = 0u;
                P3OUT = 0u;
            }
        }
    }
}