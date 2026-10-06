#ifndef USER_HOST_LINK_H
#define USER_HOST_LINK_H

/* SysTick only captures data and applies the last valid command.
 * Formatting, parsing and queue allocation run from the main loop. */
void HostLink_Init(void);
void HostLink_Tick(void);
void HostLink_Poll(void);

#endif
