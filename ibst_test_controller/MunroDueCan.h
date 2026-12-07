// Same wrapper as Munro-VCU: an explicit sketch-relative path, so Arduino cannot silently substitute a globally
// installed due_can library (upstream due_can has a TX mailbox race fixed in MunroDueCan 1.0.0).
#ifndef MUNRO_DUE_CAN_PROJECT_INCLUDE_H
#define MUNRO_DUE_CAN_PROJECT_INCLUDE_H

#include "src/MunroDueCan/src/MunroDueCan.h"

#if MUNRO_DUE_CAN_API_VERSION != 0x010000UL
#error "ibst_test_controller requires MunroDueCan API 1.0.0 (run Setup.ps1)"
#endif

#if !MUNRO_DUE_CAN_CAP_ATOMIC_TX
#error "ibst_test_controller requires atomic CAN transmission"
#endif

#endif
