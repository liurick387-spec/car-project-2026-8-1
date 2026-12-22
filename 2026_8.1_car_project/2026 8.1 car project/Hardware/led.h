#ifndef _LED_H
#define _LED_H
#include "ti_msp_dl_config.h"


void LED_ON(void);
void LED_OFF(void);
void LED_Toggle(void);
void LED_Flash(uint16_t time);

/* J5接口PA8上的外接LED，采用高电平点亮。 */
void EXT_LED_ON(void);
void EXT_LED_OFF(void);
void EXT_LED_Toggle(void);
#endif 
