/*
|=========================================================================
|
|  DMC_CFG.C   5/04/04  - config routines for DMC
|
|  Config Menu Routines.  These routines provide a mechanism for
|  non-volatile storage and control of configuration items.
|
|  Routines in this module:
|    CFG_ENTER()  -  interactive entry of CONFIG parameters
|    CFG_UTIL()  -  CONFIG[] utility menu
|    CFG_SAVE()  -  save CONFIG[] to FLASH memory
|    CFG_INIT()  -  initialize CONFIG[] array from FLASH
|
|=========================================================================
*/

#include <stdio.h>
#include <regf040.h>	 // SFR declarations

#include "dmc.h"
#include "dmc_uart.h"
#include "dmc_mtr.h"

#define  CFG_C
#include "dmc_cfg.h"
#undef   CFG_C

/*
|-------------------------------------------------------------------------
|  CFG_ENTER()  -  interactive entry of CONFIG parameters
|
|  This routine prompts the user to view and optionally adjust
|  configuration parameter values.  Each parameter is displayed
|  as a text string followed by the value.   The user can
|  enter a new value or skip it and move to the next parameters.
|
|  These actions are supported:
|
|    <Enter> - advanced to next parameter.
|    <Bksp>  - backup to previous parameter.
|    <Esc>   - abort entry, exit menu
|    value<Enter> - store new value.  Value is limited to
|                   appropriate min/max range for the particular
|                   parameter.
|
|   0x(value)  - enter HEX value.
|
|
|--------------------------------------------------------------------------
*/
void cfg_enter(void)
{
    int itemp;
    int stat;


    BYTE i;
    BYTE fmt;
    BYTE addr;
    int  min;
    int  max;
    BYTE update_flag;

    update_flag = 0;
    W();printf("\n*** Configure System Values ***\n");
    i = 0;
    while(i < NUM_CFG_DEF){
        addr = cfg[i].cfg_addr;
        fmt = cfg[i].disp_format;
        min = cfg[i].min_data;
        max = cfg[i].max_data;

        itemp = config[addr];
        W();printf("%s", cfg[i].desc);
        if(fmt == 0) { /* unsigned decimal */
            W();printf(" [%6u]: ", itemp);
        }
        else if(fmt == 1) {  /* signed decimal */
            W();printf(" [% 6d]: ", itemp);
        }
        else if(fmt == 2) {   /* HEX BYTE */
            W();printf(" [   %02bXh]: ", LOWBYTE(itemp));
        }
        else if(fmt == 3) {   /* HEX WORD */
            W();printf(" [ %04Xh]: ", itemp);
        }

        gets(sbuf, SBUFLEN);
        if(sbuf[0] == ESC){  /* abort entry */
            break;
        }
        else if(sbuf[0] == '\b'){   /* backup one parameter */
            if(i > 0)
                i--;
            W();printf("\n");
        }
        else{
            /* allow entry in any format */
            stat = sscanf(sbuf, "%i", &itemp);
            if(stat == 1){
                if(fmt == 1) {  /* signed */
                    if(itemp > max)
                       itemp = max;
                    else if(itemp < min)
                       itemp = min;
                }
                else{  /* unsigned */
                    if((WORD)itemp > (WORD)max)
                       itemp = max;
                    else if((WORD)itemp < (WORD)min)
                       itemp = min;
                }
                config[addr] = itemp;
                update_flag = 1;

                switch(cfg[i].action){
                    case 0:   /* no action */
                    default:
                        break;

                    case 1:   /* Update motor run-time parameters */
                        update_mtr_run_param(0xFF);
                        if (motor1_online) {
                            EA = 0;
                            return_to_init = 0x03;
                            EA = 1;
                        }
                        break;

                    case 2:
                        break;

                }
            }  /* end if stat==1 */
            else{  /* nothing entered - advance to next item */
                i++;
            }
        }
    }

    // If any value was updated, then we need to also update
    // non-volatile array in FLASH.
    //
    if(update_flag){
        W();cfg_save();
    }
    W();printf("\n");
}




/*
|-------------------------------------------------------------------------
|  CFG_UTIL()  -  CONFIG[] utility menu
|-------------------------------------------------------------------------
*/
void cfg_util(void)
{
    char c;
    BYTE addr;
    int itemp;
    int stat;
    BYTE update_flag;

#if 0
    W();printf("\nCFG Utility Menu> 1=Edit, 2=Load Defaults, 3=Show Non-Defaults, 4=Lock FLASH: ");
#else
    W();printf("\nCFG Utility Menu> 1=Edit, 2=Load Defaults, 3=Show Non-Defaults: ");
#endif
    while (!RI0) W();   c=getchar();    //ver0.19_#1
    if(c == '1'){  /* interactive Edit */
        addr = 0;
        update_flag = 0;
        while(1){
            W();printf("\nEnter CONFIG Addr [0..63]: ");
            gets(sbuf, SBUFLEN);
            if(sbuf[0] == ESC)
               break;
            stat = sscanf(sbuf, "%d", &itemp);
            if(stat == 1){
                addr = itemp;
                if(addr > CONFIG_SIZE)
                    addr = CONFIG_SIZE-1;
            }
            while(1){
                itemp = config[addr];
                W();printf("CONFIG addr:%3bd data:% 6d [%04X] ",
                    addr, itemp, itemp);

                gets(sbuf, SBUFLEN);
                c = sbuf[0];
                if(c == ESC){  /* abort entry */
                    break;
                }
                else if(c == '\b'){
                   if(addr != 0)
                       addr--;
                   else
                       addr = CONFIG_SIZE-1;
                   W();printf("\n");
                }
                else if(c == 0){   /* '\n' */
                   addr++;
                   if(addr > CONFIG_SIZE-1)
                       addr = 0;
                }
                else{
                    /* allow entry in any format */
                    stat = sscanf(sbuf, "%i", &itemp);
                    if(stat == 1){
                        config[addr] = itemp;
                        update_flag = 1;
                    }
                }
            }
        }
        if(update_flag){
            W();cfg_save();
        }
    }
    else if(c == '2'){
        W();printf("\nOK to load entire CONFIG with defaults? (Y/N): ");
        while (!RI0) W();   c=getchar();    //ver0.19_#1
        if(c == 'Y' || c == 'y'){
            cfg_load_def();
        }
    }
    else if(c == '3'){
        W();printf("\nValues which differ from default...");
        c = 0;
        for(addr=0; addr<CONFIG_SIZE; addr++){
            if(config[addr] != cfg_def[addr]){
                W();printf("\nLoc:%2bd Value:% 6d [%04X]  Default:% 6d [%04X]",
                    addr, config[addr], config[addr], cfg_def[addr], cfg_def[addr]);
                c++;
            }
        }
        W();printf("\n %bd values differ.", c);
    }
#if 0
|   else if(c == '4'){
|       W();printf("\nOK to lock FLASH from JTAG reads? (Y/N): ");
|       while (!RI0) W();   c=getchar();    //ver0.19_#1
|       if(c == 'Y' || c == 'y'){
|           flash_write(0xFDFF, 0);   /* Read Lock Byte */
|       }
|       W();printf("\nRead Lock Byte: %02bX", *(BYTE code *)0xFDFF);
|   }
#endif
    W();printf("\n");
}


/*
|--------------------------------------------------------------------
|   CFG_SAVE()  -  save CONFIG[] to FLASH memory
|
|   This function will copy all values in the config[] array into
|   Flash memory.   The flash sector is first erased, and then
|   all values are copied.
|
|   Note#1: This routine requires approx 50msec to complete and
|           interrupts are disabled during operation.
|--------------------------------------------------------------------
*/
void cfg_save(void)
{
    BYTE i;     /* must be internal data (non-xdata) */


    ea_flg = EA;
    EA = 0;   /* don't let anything interrupt us here (including CP0 pwr down) */
    if (config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIP3)  BLINK_LED_N=0; // cfg_save()

    SFRPAGE = 0;
    FLSCL = 0x81;   /* enable FLASH read/writes */
    PSCTL = 0x04;   /* SFLE=1 - enable scratchpad flash access */

    PSCTL = 0x07;   /* SFLE=1, PSEE=1, PSWE=1 - enable Erase */
    cfg_dat_wr[0] = 0x00;   /* dummy write to initiate sector erase */
    PSCTL = 0x05;   /* disable flash erase, allow write */

    W();
    /* copy all values from config[] into FLASH sector */
    for(i=0; i<CONFIG_SIZE; i++){
        // Caution! - here we can read normal xdata locations (i.e. config[])
        // but writes are directed to flash instead of xdata.  These
        // memories overlap in this mode.
        if (config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIP3)  BLINK_LED_N=1; // cfg_save()
        if(config[i] != 0xFFFF)
            cfg_dat_wr[i] = config[i];
        if (config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIP3)  BLINK_LED_N=0; // cfg_save()
    }

    PSCTL = 0x00;    /* SFLE=0 - disable scratchpad access */
    FLSCL = 0x80;    /* disable access to FLASH */
    if (config[CFG_DB_CALC_N_OP] & DB_MTR_CTRL_BLIP3)  BLINK_LED_N=1; // cfg_save()
    EA = ea_flg;
    W();printf("\nConfig saved by cfg_save().");

}


/*
|--------------------------------------------------------------------
|  CFG_INIT()  -  initialize CONFIG[] array from FLASH
|
|  This routine will copy all values in a FLASH sector into
|  a working configuration array:  config[].
|
|--------------------------------------------------------------------
*/
void cfg_init(void)
{
    BYTE i;

    SFRPAGE = 0;
    ea_flg = EA;
    EA = 0;         /* just to be safe... */
    FLSCL = 0x81;   /* enable FLASH read/writes */
    PSCTL = 0x04;   /* SFLE=1 - enable scratchpad flash access */

    /* copy all values from FLASH sector into XDATA array */
    for(i=0; i<CONFIG_SIZE; i++){
        config[i] = cfg_dat_rd[i];
    }

    PSCTL = 0x00;    /* SFLE=0 - disable scratchpad access */
    FLSCL = 0x80;    /* disable access to FLASH */


    /* If CFG Version is different - force autoload of all defaults */
    if(config[CFG_VERS] != cfg_def[CFG_VERS]){
        cfg_load_def();
    }

    EA = ea_flg;       
}

/*
|--------------------------------------------------------------------
|  CFG_LOAD_DEF()  - load NV Defaults
|--------------------------------------------------------------------
*/
void cfg_load_def(void)
{
    BYTE addr;

    W();printf("\nLoading CONFIG defaults (VERS:%d)...", cfg_def[CFG_VERS]);
    for(addr=0; addr<CONFIG_SIZE-1; addr++) {  /* all except SERNO */
       config[addr] = cfg_def[addr];
    }
    W();cfg_save();  /* copy to FLASH sector */
}


#if 0   // not currently used
/*
|--------------------------------------------------------------------
|  FLASH_WRITE()  - write BYTE value to FLASH memory
|
|  This routine will write an BYTE value to an arbitrary FLASH
|  memory location.   It assumes the location was previously
|  erased.
|--------------------------------------------------------------------
*/
void flash_write(WORD addr, BYTE val)
{
    BYTE btemp;

    /* qualify write data such that bits can go from 1->0, but not 0->1 */
    btemp = *(BYTE code *)addr;  /* get current FLASH contents */
    val = val & btemp;

    EA = 0;   /* hold off interrupts during this wildness */
    SFRPAGE = 0;
    FLSCL = 0x81;   /* FLWE=1 - enable FLASH read/writes */
    PSCTL = 0x01;   /* SFLE=0, PSEE=0, PSWE=1 - enable flash write (not erase) */
    /* now XDATA writes will be directed to CODE FLASH */

    *(BYTE xdata *)addr = val;

    PSCTL = 0x00;    /* SFLE=0 - disable scratchpad access */
    FLSCL = 0x80;    /* disable access to FLASH */
    EA = 1;

}
#endif


/* end dmc_cfg.c */
