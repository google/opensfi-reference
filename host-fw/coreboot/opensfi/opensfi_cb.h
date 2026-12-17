/* Copyright 2026 Google LLC
 *  SPDX-License-Identifier: BSD-2-Clause-Patent */

#ifndef OPENSFI_CB_H_
#define OPENSFI_CB_H_

#include <stdbool.h>
#include <stdint.h>

bool opensfi_stage_in_romstage(uint32_t stage_id);
void opensfi_romstage_init(void);

#endif /* OPENSFI_CB_H_ */
