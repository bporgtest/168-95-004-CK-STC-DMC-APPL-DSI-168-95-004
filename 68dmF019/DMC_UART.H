/*  DMC_UART.H   -  include file for DMC_UART.C  */



//  *** Global Values ***
//  These values are owned by UART.C module and
//  are "extern" to other modules.
//
#ifdef UART_C
  #define  _EXTRN_            // inside UART.C module
#else
  #define  _EXTRN_  extern    // all other modules
#endif



#define  SBUFLEN    80
_EXTRN_ xdata  char sbuf[SBUFLEN];


#define  USE_IRQ     0        // 1=use interrupts for SIO

#if USE_IRQ
/* TX buffer for interrupt routines */
#define  TX_BUF_LEN  1024     /* size of TX buffer - must be power of 2 */
_EXTRN_ xdata  char tx_buf[TX_BUF_LEN];
_EXTRN_ xdata unsigned int tx_in, tx_out;  /* head, tail ptrs to buffer */
_EXTRN_ xdata  char rx_char;       /* single char RX buffer */
_EXTRN_ bit  tx_busy;              /* 1=TX currently busy */
#endif


//  *** Function Prototypes ***
void init_uart(void);
char putchar (char c);
void clear_screen(void);
char *gets(char *s, int mxlen);
char getchar(void);
char _getkey(void);
char if_getchar(void);

//   *** Useful Defines ***
#define  ESC      0x1B
#define  CNTL_A   ('A' - 0x40)
#define  CNTL_C   ('C' - 0x40)
#define  CNTL_R   ('R' - 0x40)
#define  CNTL_S   ('S' - 0x40)


#undef _EXTRN_       