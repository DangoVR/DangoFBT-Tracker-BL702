/* Zephyr thread analyzer: not available on the FreeRTOS compat layer (ZCSTACKS on the CDC port instead). */
#ifndef ZC_ZEPHYR_DEBUG_THREAD_ANALYZER_H
#define ZC_ZEPHYR_DEBUG_THREAD_ANALYZER_H
static inline void thread_analyzer_print(unsigned int cpu) { (void)cpu; }
#endif
