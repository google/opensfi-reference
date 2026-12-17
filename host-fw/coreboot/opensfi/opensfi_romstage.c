/* Copyright 2026 Google LLC
 *  SPDX-License-Identifier: BSD-2-Clause-Patent */

#include <arch/io.h>
#include <cbmem.h>
#include <console/console.h>
#include <string.h>
#include <timer.h>

#include <opensfi/OpenSfi.h>
#include "opensfi_cb.h"

#define OPENSFI_CB_TL_MIN_SIZE          16384U
#define OPENSFI_CB_MAX_RECONFIG_ITERS   8U

static void cb_append_telemetry(XFERLIST_HEADER *tl,
				uint32_t stage_id,
				uint32_t iteration,
				SFIStatus status,
				uint64_t duration_us,
				uint32_t out_flags)
{
	XFERLIST_STAGE_TELEMETRY_DESC desc;

	memset(&desc, 0, sizeof(desc));
	desc.StageID               = stage_id;
	desc.Iteration             = iteration;
	desc.Status                = status;
	desc.DurationUs            = duration_us;
	desc.OutputFlags           = out_flags;
	desc.TransferListUsedBytes = tl->UsedSize;

	(void)XferListAppend(tl, XFERLIST_TAG_STAGE_TELEMETRY,
			     &desc, (uint32_t)sizeof(desc));
}

void opensfi_romstage_init(void)
{
	const SFI_STAGE_MANIFEST *manifest;
	SFI_INPUT_ENVELOPE in_env;
	SFI_OUTPUT_ENVELOPE out_env;
	XFERLIST_HEADER *tl;
	struct stopwatch sw;
	SFIStatus status;
	uint32_t tl_cap;
	uint32_t idx;
	uint32_t iter;
	uint64_t us;

	manifest = GetSiliconStageManifest();
	if (manifest == NULL) {
		printk(BIOS_ERR, "[openSFI-CB-ROM] Stage manifest is NULL\n");
		return;
	}

	printk(BIOS_INFO,
	       "[openSFI-CB-ROM] FAS v%u.%u orchestrator starting (target=%s, stages=%u)\n",
	       OPENSFI_SPEC_VERSION_MAJOR,
	       OPENSFI_SPEC_VERSION_MINOR,
	       manifest->TargetName ? manifest->TargetName : "unknown",
	       manifest->StageCount);

	memset(&in_env, 0, sizeof(in_env));
	memset(&out_env, 0, sizeof(out_env));
	in_env.StructVersion  = SFI_ENVELOPE_VERSION_1;
	in_env.TotalSize      = (uint32_t)sizeof(in_env);
	in_env.OutputCapacity = (uint32_t)sizeof(out_env);
	in_env.Flags          = SFI_INPUT_FLAG_ALLOW_FALLBACK;

	stopwatch_init(&sw);
	status = InitializeSilicon(&in_env, &out_env, SFI_INIT_STAGE_LIB_INIT);
	us = (uint64_t)stopwatch_duration_usecs(&sw);
	if (status == SFI_STATUS_UNSUPPORTED_SOC) {
		printk(BIOS_WARNING,
		       "[openSFI-CB-ROM] Hardware SoC rejected: SFI_STATUS_UNSUPPORTED_SOC (0x%llx)\n",
		       (unsigned long long)status);
		return;
	}
	if (SFI_IS_ERROR(status)) {
		printk(BIOS_ERR, "[openSFI-CB-ROM] LIB_INIT failed: 0x%llx\n",
		       (unsigned long long)status);
		return;
	}

	tl_cap = out_env.RecommendedTlSize;
	if (tl_cap < OPENSFI_CB_TL_MIN_SIZE)
		tl_cap = OPENSFI_CB_TL_MIN_SIZE;

	tl = cbmem_add(CBMEM_ID_OPENSFI_TL, tl_cap);
	if (tl == NULL) {
		printk(BIOS_ERR, "[openSFI-CB-ROM] cbmem_add(CBMEM_ID_OPENSFI_TL, %u) failed\n",
		       tl_cap);
		return;
	}

	status = XferListInit(tl, tl_cap);
	if (SFI_IS_ERROR(status)) {
		printk(BIOS_ERR, "[openSFI-CB-ROM] XferListInit failed: 0x%llx\n",
		       (unsigned long long)status);
		return;
	}

	cb_append_telemetry(tl, SFI_INIT_STAGE_LIB_INIT, 0U, status, us, out_env.Flags);

	out_env.TransferListAddr = (uint64_t)(uintptr_t)tl;
	out_env.TransferListSize = tl_cap;

	for (idx = 0U; idx < manifest->StageCount; idx++) {
		const SFI_STAGE_ENTRY *stage;

		stage = &manifest->Stages[idx];
		if (!opensfi_stage_in_romstage(stage->StageID))
			continue;

		iter = 0U;
		do {
			in_env.Iteration = iter;
			stopwatch_init(&sw);
			status = InitializeSilicon(&in_env, &out_env, stage->StageID);
			us = (uint64_t)stopwatch_duration_usecs(&sw);

			cb_append_telemetry(tl, stage->StageID, iter, status, us, out_env.Flags);

			printk(BIOS_INFO,
			       "[openSFI-CB-ROM] Stage %u (%s) iter=%u: status=0x%llx elapsed=%llu us TL=%u/%u B\n",
			       stage->StageID,
			       stage->StageName ? stage->StageName : "",
			       iter,
			       (unsigned long long)status,
			       (unsigned long long)us,
			       tl->UsedSize,
			       tl->TotalSize);

			if (status == SFI_STATUS_RESET_REQUIRED) {
				printk(BIOS_WARNING,
				       "[openSFI-CB-ROM] Stage %u requested warm reset (SFI_STATUS_RESET_REQUIRED); issuing platform reset\n",
				       stage->StageID);
				outb(0x06, 0xCF9);
				for (;;)
					__asm__ volatile ("hlt");
			}

			if (status == SFI_STATUS_RECONFIG_REQUIRED) {
				iter++;
				continue;
			}
			break;
		} while (iter < OPENSFI_CB_MAX_RECONFIG_ITERS);

		if (SFI_IS_ERROR(status) && (stage->Flags & SFI_STAGE_FLAG_OPTIONAL) == 0U) {
			printk(BIOS_ERR, "[openSFI-CB-ROM] Mandatory stage %u failed: 0x%llx\n",
			       stage->StageID, (unsigned long long)status);
			break;
		}
	}

	printk(BIOS_INFO,
	       "[openSFI-CB-ROM] Transfer List persisted in CBMEM @ %p (used=%u/%u B, csum=0x%02x)\n",
	       tl, tl->UsedSize, tl->TotalSize, tl->Checksum);
}
