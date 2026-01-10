#include <msp430.h>

/* Fixed-width integer types */
typedef unsigned char uint8_t;  /* 8-bit  */
typedef unsigned int uint16_t;  /* 16-bit */
typedef unsigned long uint32_t; /* 32-bit */

/* Configuration */ // Avoid macro conflict with MSP430 header
#define SUDOKU_N 9u

/* Inputs */             // According to data
#define ENABLE_PIN BIT0  /* P1.0 enable */
#define TRIGGER_PIN BIT7 /* P1.7 interrupt */

/* Low-power choice */ // The programm starts w\ LPM
#define LPM_BITS LPM0_bits

/* Globals */
static uint8_t sudoku_array[SUDOKU_N][SUDOKU_N]; // saves the solution that has to be checked

static uint8_t rows_passed_check[SUDOKU_N];
static uint8_t cols_passed_check[SUDOKU_N];
static uint8_t sub_grids_passed_check[SUDOKU_N];

static volatile uint8_t g_request = 0u; // set by ISR

/* Approach A */
struct targetSearchArea
{
    uint8_t row_init; /* starting row */
    uint8_t row_fin;  /* final row */
    uint8_t col_init; /* starting column */
    uint8_t col_fin;  /* final column */
};

/* Sudoku init */
static void sudoku_init_valid_base(void)
{
    uint8_t r, c;
    for (r = 0u; r < 9u; r++)
    {
        for (c = 0u; c < 9u; c++)
        {
            sudoku_array[r][c] = (uint8_t)(((r * 3u + (r / 3u) + c) % 9u) + 1u);
        }
    }
}

/*  Approach A: validity_check(area)  */
/* Returns 1 if the area contains exactly digits 1..9 once each, else 0 */
static uint8_t validity_check(const struct targetSearchArea *a)
{
    uint16_t mask = 0u;            /* bits 0..8 correspond to digits 1..9 */
    const uint16_t FULL = 0x01FFu; /* 9 bits set */
    uint8_t r, c;

    for (r = a->row_init; r <= a->row_fin; r++)
    {
        for (c = a->col_init; c <= a->col_fin; c++)
        {
            uint8_t v = sudoku_array[r][c];
            uint16_t bit;
            if ((v < 1u) || (v > 9u))
                return 0u; /* out of range */

            bit = (uint16_t)1u << (uint16_t)(v - 1u);
            if (mask & bit)
                return 0u; /* duplicate */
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
    for (i = 0u; i < 9u; i++)
    {
        area.row_init = i;
        area.row_fin = i;
        area.col_init = 0u;
        area.col_fin = 8u;
        rows_passed_check[i] = validity_check(&area);
    }

    /* Columns */
    for (i = 0u; i < 9u; i++)
    {
        area.row_init = 0u;
        area.row_fin = 8u;
        area.col_init = i;
        area.col_fin = i;
        cols_passed_check[i] = validity_check(&area);
    }

    /* 3x3 subgrids */
    for (i = 0u; i < 9u; i++)
    {
        uint8_t br = (uint8_t)((i / 3u) * 3u);
        uint8_t bc = (uint8_t)((i % 3u) * 3u);

        area.row_init = br;
        area.row_fin = (uint8_t)(br + 2u);
        area.col_init = bc;
        area.col_fin = (uint8_t)(bc + 2u);

        sub_grids_passed_check[i] = validity_check(&area);
    }
}

/* Output mapping */
static void output_results_to_ports(void)
{
    uint8_t i;
    uint8_t rows_ok = 1u, cols_ok = 1u, boxes_ok = 1u;
    uint8_t fail_rows = 0u, fail_cols = 0u, fail_boxes = 0u;

    for (i = 0u; i < 9u; i++)
    {
        if (!rows_passed_check[i])
        {
            rows_ok = 0u;
            fail_rows++;
        }
        if (!cols_passed_check[i])
        {
            cols_ok = 0u;
            fail_cols++;
        }
        if (!sub_grids_passed_check[i])
        {
            boxes_ok = 0u;
            fail_boxes++;
        }
    }

    /* Port2 flags */
    {
        uint8_t overall = (uint8_t)(rows_ok & cols_ok & boxes_ok);
        uint8_t p2 = 0u;

        if (overall)
            p2 |= BIT0;
        if (rows_ok)
            p2 |= BIT1;
        if (cols_ok)
            p2 |= BIT2;
        if (boxes_ok)
            p2 |= BIT3;

        P2OUT = p2;
        // 0x0F (0000 1111): all �� (overall+rows+cols+boxes)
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
    P1SEL &= (uint8_t)~(ENABLE_PIN | TRIGGER_PIN);
    P2SEL = 0u;
    P3SEL = 0u;

    /* Outputs (for register observation) */
    P2DIR = 0xFFu;
    P2OUT = 0u;
    P3DIR = 0xFFu;
    P3OUT = 0u;

    /* Inputs: P1.0 enable, P1.7 interrupt */
    P1DIR &= (uint8_t)~(ENABLE_PIN | TRIGGER_PIN);

    /* Interrupt on P1.7 */
    P1IES |= TRIGGER_PIN;  /* falling edge */
    P1IFG &= ~TRIGGER_PIN; /* clear pending */
    P1IE |= TRIGGER_PIN;   /* enable interrupt */
}

/* ISR */
#pragma vector = PORT1_VECTOR
__interrupt void port1_isr(void)
{
    // to work, it must be P1IFG.7 = 1 the moment we enter ISR
    if (P1IFG & TRIGGER_PIN)
    {
        P1IFG &= (uint8_t)~TRIGGER_PIN;      /* clear flag */
        g_request = 1u;                      /* request new cycle-->signal main */
        __bic_SR_register_on_exit(LPM_BITS); /* wake main/exit LPM on return */
    }
}

/* main */
int main(void)
{
    gpio_init();
    __enable_interrupt();

    while (1)
    {
        /* Enter low power until interrupt arrives */
        __bis_SR_register(LPM_BITS | GIE);

        /* After wake-up due to ISR (interrupt) */
        if (g_request)
        {
            g_request = 0u;

            /* Check enable pin (P1.0) */
            if (P1IN & ENABLE_PIN)
            {

                /* !!do not allow preemption during init+check */
                __disable_interrupt();

                sudoku_init_valid_base();

                run_checks_approach_A();

                output_results_to_ports();

                __enable_interrupt();
            }
            else
            {
                /* Not enabled: keep outputs cleared */
                P2OUT = 0u;
                P3OUT = 0u;
            }
        }
    }
}