#pragma once
#include <stdbool.h>

/* Radio changes are serialized by the ESB driver's irq_lock. */
void pcb2_fem_radio(bool enabled);
void pcb2_fem_usb(bool awake);
bool pcb2_fem_active(void);
bool pcb2_fem_tx_ready(void);
bool pcb2_fem_prepare_tx(void);
void pcb2_fem_tx_done(void);
void pcb2_fem_dump(void);
