/*   11/20/03
|=========================================================================
|
|  DMC_UART.C
|
|  Routines to handle Serial Port UART task using Cygnal 8051C040 UART0.
|
|  Routines in this module:
|   INIT_UART()  -  initialize serial debug channel
|   if_getchar()  - return serial character (if available)
|   _getkey() - low level get character (no echo)
|   gets() - input string
|   clear_screen()  -  clear debug terminal screen
|   PUTCHAR() - send char to terminal
|
|  These routines are setup to work in conjunction with the
|  Keil library routines:
|    getchar()
|    printf()
|    scanf()
|    etc...
|
|  Notes:
|    1)  CAUTION!!! - these routines set the SFRPAGE register to 0
|        to access the serial registers.   Calling routines must remember
|        to restore SFRPAGE values as needed between printouts.
|
|
|  Created:  4/28/03  S. Taylor
|  Updated:  4/29/03  S. Taylor
|=========================================================================
*/

#include <regf040.h>	 // SFR declarations
#include <ctype.h>       // isprint()
#include "dmc.h"
#include "dmc_cfg.h"      // CFG defines

#define UART_C
#include "dmc_uart.h"        // global defines
#undef  UART_C

/*** local prototypes ***/
#if USE_IRQ
void low_putc(char c);
#endif

/*
|-------------------------------------------------------------------------
|   INIT_UART()  -  initialize serial debug channel
|--------------------------------------------------------------------------
*/
void init_uart(void)
{
    /* Setup UART0
    |    19200 baud, 8N1, polled mode
    |    Timer 1 provides baud clock.
    |    Timer1 clk = sysclk = 24e6 (assumes SMOD=1)
    |    Reload = 256-(clk/16*baud)=256-(1.5e6/19200)=256-78=178
    |
    |   Note: sysclk should be configured for 24.000mhz prior to
    |         coming here...
    */
    SFRPAGE = TIMER01_PAGE;   /* also UART0_PAGE (0) */
    CKCON |= 0x10;   // Timer1.clk=sysclk, timer0.clk=unchanged
    TMOD = (TMOD & 0x0F) | 0x20;  // Timer1=8-bit autoreload (mode2)
    TL1 = 0xFF;      // immediate reload
    TH1 = 178;       // 19200 baud
    TR1 = 1;         // go

    SSTA0 = 0x10;    // SMOD0=1, RX/TXclk=timer1
    SCON0 = 0x50;    // mode 1: 8-bit UART

#if USE_IRQ
    TI0 = 0;         // ready to send
    RI0 = 0;         // none received
    PS = 1;          // high priority
    rx_char = 0;     // none char received
    tx_in = 0;       // FIFO head pointer
    tx_out = 0;      // FIFO tail pointer
    tx_busy = 0;
    ES0 = 1;         // enable UART0 interrupts (RX & TX)
#else  // use polled mode
    TI0 = 1;         // start with TX Ready
    RI0 = 0;         // none received
    ES0 = 0;         // disable UART0 interrupts
#endif

}



/*
|--------------------------------------------------------------
|  if_getchar()  - return serial character (if available)
|
|  return next character if available, otherwise
|  return NULL (0);
|--------------------------------------------------------------
*/
char if_getchar(void)
{
    xdata char c;

#if USE_IRQ
    if(rx_char != 0)
        c = getchar();  //ver0.19_#1 comment: Wdog strobing not required!
    else
        c = 0;  /* none ready */
#else  // polled mode
    SFRPAGE = UART0_PAGE;   /* page 0 */
    if(RI0){
        c = getchar();  //ver0.19_#1 comment: Wdog strobing not required!
    }
    else{
        c = 0;
    }
#endif
    return(c);
}


/*
|--------------------------------------------------------------
|  _getkey() - low level get character (no echo)
|
|  return next character - wait if needed
|
|  NOTE: ver0.19_#1  _getkey() doesn't block watchdog-strobing
|        as long as it is only called from gets()
|--------------------------------------------------------------
*/
char _getkey (void)
{
    xdata char c;

#if USE_IRQ   // interrupt version
    while(rx_char == 0){};  /* wait for character ready */
    c = rx_char;
    rx_char = 0;
#else   // polled mode
    SFRPAGE = UART0_PAGE;   /* page 0 */
    while(!RI0) W();  /* wait for character ready */  //ver0.19_#1  _getkey()
    c = SBUF0;
    RI0 = 0;
#endif
    return(c);
}


/*
|--------------------------------------------------------------
|  gets() - input string
|
|  This routine replaces the standard library version of gets().
|  This version will abort on any <ESC> or <Cntrl-C> key and
|  will leave an <ESC> character in the first string position.
|  Otherwise it works the same as the normal gets().
|
|  Note:  this routine includes MXLEN parameter to match the
|         verion in the Keil library, even though this isn't
|         standard ANSI.
|--------------------------------------------------------------
*/
char *gets(char *s, int mxlen)
{
    xdata char c;
    xdata char *ps;

    ps = s;   /* mark beginning of string */
    while(1){
        c = _getkey();  /* no echo */
#if 1
        if(c == '\r'){
            putchar('\n');   /* also echo's '\r' */
            break;
        }
#else
        if(c == '\n'){
            putchar(c);
            break;
        }
#endif
        else if(c == ESC){  /* abort on <ESC> */
            s = ps;  /* dump any char's so far */
            *s++ = ESC;
            break;
        }
        else if(c == CNTL_C){
            s = ps;
            *s++ = ESC;
            break;
        }
        else if(c == '\b'){  /* BKSP */
            if(s > ps){  /* any char in string? */
                putchar('\b');
                putchar(' ');
                putchar('\b');
                s--;
            }
            else{   /* return with just <BKSP> in buffer */
                s = ps;
                *s++ = c;
                break;
            }
        }
        else if((s-ps) >= mxlen) {   /* stop when full */
            break;
        }
        else{
            *s++ = c;
            putchar(c);  /* echo */
        }
    }

    *s = '\0';
    if((c == ESC)||(c == CNTL_C))
        return(0);
    else
        return(s);
}



/*
|-------------------------------------------------------------------------
|   clear_screen()  -  clear debug terminal screen
|--------------------------------------------------------------------------
*/
void clear_screen(void)
{

#if 1
    if((BYTE)config[CFG_DB_TERM_TYPE] == 1){    /* VT52 terminal (Hyperterminal) */
        putchar(ESC);
        putchar('H');  /* home */
        putchar(ESC);
        putchar('J');  /* clr screen */
    }
    else{    /* TV910/920 terminal (XTALK) */
        putchar(26);   /* ^Z = home & clr screen */
    }
#else
    putchar(26);   /* ^Z = home & clr screen */
#endif
}


/*
|-------------------------------------------------------------------------
|  PUTCHAR() - send char to terminal
|     expands '\n' into CR LF
|--------------------------------------------------------------------------
*/
char putchar (char c)  {

#if USE_IRQ  //  Interrupt version
    if (c == '\n')
        low_putc('\r');
    low_putc(c);
    return (c);

#else  // use simple polled mode
    SFRPAGE = UART0_PAGE;   /* page 0 */
    if (c == '\n')  {
        while (!TI0);
        TI0 = 0;
        SBUF0 = '\r';                /* output CR  */
    }
    while (!TI0);
    TI0 = 0;
    return (SBUF0 = c);

#endif
}


#if USE_IRQ
/*
|--------------------------------------------------------------------
|   LOW_PUTC()  -  low level PUTC for IRQ mode
|--------------------------------------------------------------------
*/
void low_putc(char c)
{

    SFRPAGE = UART0_PAGE;   /* page 0 */
    if(tx_busy){
        // if buffer is full then wait for room
        while((tx_in+1 & (TX_BUF_LEN-1)) == tx_out){};

        // push into FIFO
        tx_buf[tx_in] = c;
        tx_in = (tx_in+1) & (TX_BUF_LEN-1);
    }
    else{
        /* if empty then send directly (will get interrupt when done) */
        tx_busy = 1;
        SBUF0 = c;
    }
}

/*
|--------------------------------------------------------------------
|   SIO0_ISR()  -   UART0 interrupt service routine
|
|   This routine is executed either at the completion of
|   a TX operation or when a new character is received.
|
|   For TX interrupts, send next character from FIFO, if available.
|   For RX interrupts, grab character and store in RX_BUFF.
|
|--------------------------------------------------------------------
*/
void sio0_isr(void) interrupt 4   /* vector at 0x0023 */
{
//    P2_5_BLIP = 1;

    SFRPAGE = UART0_PAGE;   /* just to be safe (should be automatically set) */

    if(TI0){  /* previous TX complete - now ready for next char? */
        TI0 = 0;
        if(tx_in != tx_out){  /* not empty */
            SBUF0 = tx_buf[tx_out];
            tx_out = (tx_out + 1) & (TX_BUF_LEN-1);
            tx_busy = 1;
        }
        else{  /* nothing more to send */
            tx_busy = 0;
        }
    }

    if(RI0) {
        RI0 = 0;
        rx_char = SBUF0;  /* hold in single character buffer */
    }

//    P2_5_BLIP = 0;

}

#endif

/* end dmc_uart.c */

