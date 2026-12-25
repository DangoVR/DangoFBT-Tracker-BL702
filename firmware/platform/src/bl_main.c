/* SDK main file: everything else is built in the fork object library. */
extern int zc_main(void);
#if defined(ZC_IDLE_WFI)
/* Never mask interrupts or program PDS here. The normal 100 us tick,
 * radio, USB and slot timer can all preempt idle. */
void vApplicationIdleHook(void)
{
    __asm__ volatile("wfi" ::: "memory");
}
#endif
int main(void)
{
    return zc_main();
}
