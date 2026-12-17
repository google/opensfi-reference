/* Copyright 2026 Google LLC
 *  SPDX-License-Identifier: BSD-2-Clause-Patent */

#include <acpi/acpi.h>
#include <bootstate.h>
#include <cbmem.h>
#include <console/console.h>
#include <device/device.h>
#include <device/pci.h>
#include <device/pci_ops.h>
#include <string.h>
#include <timer.h>

#include <opensfi/OpenSfi.h>
#include <opensfi/OpenSfiSmbiosAcpi.h>

static const char *cb_tag_ns(uint32_t tag_id)
{
	if (tag_id < XFERLIST_TAG_OPENSFI_MIN)
		return "ArmFH";
	if (tag_id <= XFERLIST_TAG_OPENSFI_MAX)
		return "openSFI";
	if (tag_id >= XFERLIST_TAG_VENDOR_MIN && tag_id <= XFERLIST_TAG_VENDOR_MAX)
		return "Vendor";
	return "Other";
}

static const char *cb_tag_name(uint32_t tag_id)
{
	switch (tag_id) {
	case XFERLIST_TAG_EMPTY:                return "EMPTY";
	case XFERLIST_TAG_FDT:                  return "FDT";
	case XFERLIST_TAG_ACPI_TABLE_AGGREGATE: return "ACPI_TABLE_AGGREGATE";
	case XFERLIST_TAG_BOOT_MODE:            return "BOOT_MODE";
	case XFERLIST_TAG_LOG:                  return "LOG";
	case XFERLIST_TAG_RESOURCE_DESCRIPTOR:  return "RESOURCE_DESCRIPTOR";
	case XFERLIST_TAG_SMBIOS_RECORD:        return "SMBIOS_RECORD";
	case XFERLIST_TAG_CPU_TOPOLOGY:         return "CPU_TOPOLOGY";
	case XFERLIST_TAG_INTERRUPT_CTRL:       return "INTERRUPT_CTRL";
	case XFERLIST_TAG_PCIE_TOPOLOGY:        return "PCIE_TOPOLOGY";
	case XFERLIST_TAG_NUMA_AFFINITY:        return "NUMA_AFFINITY";
	case XFERLIST_TAG_UPCI_PROVENANCE:      return "UPCI_PROVENANCE";
	case XFERLIST_TAG_STAGE_TELEMETRY:      return "STAGE_TELEMETRY";
	default:                                return "CUSTOM_TAG";
	}
}

static const char *cb_upci_source(uint32_t src)
{
	switch (src) {
	case XFERLIST_UPCI_SOURCE_STATIC_FALLBACK:   return "STATIC_FALLBACK";
	case XFERLIST_UPCI_SOURCE_DYNAMIC_WIRE:      return "DYNAMIC_WIRE";
	case XFERLIST_UPCI_SOURCE_DEGRADED_FALLBACK: return "DEGRADED_FALLBACK";
	default:                                     return "NONE";
	}
}

static const char *cb_stage_name(uint32_t stage_id)
{
	switch (stage_id) {
	case SFI_INIT_STAGE_LIB_INIT:          return "LIB_INIT";
	case SFI_STAGE_MEM_INIT:               return "OSIP.MIP (MEM_INIT)";
	case SFI_STAGE_SI_RECONFIG:            return "OSIP.ARP (SI_RECONFIG)";
	case SFI_STAGE_POST_PCI_INIT:          return "OSIP.PPI (POST_PCI_INIT)";
	case SFI_STAGE_PREPARE_FOR_OS_HANDOFF: return "OSIP.OSL (PREPARE_OS)";
	case SFI_STAGE_EXIT_HOST_FW:           return "OSIP.OSL (EXIT_HOST_FW)";
	default:                               return "UNKNOWN_STAGE";
	}
}

static uint8_t cb_sum8(const uint8_t *buf, uint32_t len)
{
	uint8_t sum;
	uint32_t i;

	sum = 0U;
	for (i = 0U; i < len; i++)
		sum = (uint8_t)(sum + buf[i]);
	return sum;
}

static void cb_crosscheck_pcie(const XFERLIST_HEADER *tl)
{
	const void *pcie_ptr;
	uint32_t pcie_size;
	XFERLIST_PCIE_TOPOLOGY_HEADER hdr;
	const uint8_t *port_bytes;
	uint32_t i;
	uint32_t verified;
	uint32_t mismatch;
	uint32_t skipped;

	pcie_ptr = NULL;
	pcie_size = 0U;
	if (XferListFindFirst(tl, XFERLIST_TAG_PCIE_TOPOLOGY, &pcie_ptr, &pcie_size) != SFI_SUCCESS ||
	    pcie_size < sizeof(hdr))
		return;

	memcpy(&hdr, pcie_ptr, sizeof(hdr));
	port_bytes = (const uint8_t *)pcie_ptr + sizeof(hdr);
	verified = 0U;
	mismatch = 0U;
	skipped = 0U;

	for (i = 0U;
	     i < hdr.PortCount &&
	     sizeof(hdr) + (i + 1U) * sizeof(XFERLIST_PCIE_ROOT_PORT_DESC) <= pcie_size;
	     i++) {
		XFERLIST_PCIE_ROOT_PORT_DESC port;
		struct device *dev;
		uint32_t vid_did;
		uint8_t cap_off;
		uint8_t cap_iter;
		bool found;

		memcpy(&port, port_bytes + i * sizeof(port), sizeof(port));
		dev = pcidev_path_on_bus(port.Bus, PCI_DEVFN(port.Device, port.Function));
		if (dev == NULL) {
			skipped++;
			continue;
		}

		vid_did = pci_read_config32(dev, 0x00);
		if (vid_did == 0xFFFFFFFFU || vid_did == 0U) {
			skipped++;
			continue;
		}

		cap_off = (uint8_t)(pci_read_config8(dev, 0x34) & 0xFCU);
		found = false;
		for (cap_iter = 0U; cap_iter < 32U && cap_off >= 0x40U; cap_iter++) {
			uint32_t cap_hdr;

			cap_hdr = pci_read_config32(dev, cap_off);
			if ((cap_hdr & 0xFFU) == 0x10U) {
				uint32_t dev_port_type;
				uint32_t slot_impl;
				uint32_t lnkcap;
				uint32_t sltctl;
				bool hw_pwr_off;
				bool hw_hotplug_en;
				bool policy_en;
				bool policy_hotplug;
				bool match;

				found = true;
				dev_port_type = (cap_hdr >> 20) & 0x0FU;
				slot_impl = (cap_hdr >> 24) & 0x01U;
				if (dev_port_type != 4U || slot_impl == 0U) {
					skipped++;
					break;
				}
				lnkcap = pci_read_config32(dev, cap_off + 0x0C);
				sltctl = pci_read_config32(dev, cap_off + 0x18);

				hw_pwr_off     = ((sltctl >> 10) & 0x01U) != 0U;
				hw_hotplug_en  = ((sltctl & 0x0028U) == 0x0028U);
				policy_en      = ((port.Flags & XFERLIST_PCIE_PORT_FLAG_ENABLED) != 0U);
				policy_hotplug = policy_en && ((port.Flags & XFERLIST_PCIE_PORT_FLAG_HOTPLUG) != 0U);
				match          = (hw_pwr_off == (!policy_en)) &&
						 (hw_hotplug_en == policy_hotplug);
				if (match)
					verified++;
				else
					mismatch++;

				printk(BIOS_INFO,
				       "[openSFI-CB-RAM] PCIe HW Audit %04x:%02x:%02x.%u (%s) VID:DID=%04x:%04x "
				       "LNKCAP=Gen%u/x%u SLTCTL_PCC=%u(en=%u) SLTCTL_HPIE=%u(hp=%u) [%s]\n",
				       port.Segment, port.Bus, port.Device, port.Function,
				       port.SlotDesignation,
				       vid_did & 0xFFFFU, (vid_did >> 16) & 0xFFFFU,
				       lnkcap & 0x0FU, (lnkcap >> 4) & 0x3FU,
				       hw_pwr_off ? 1U : 0U,
				       policy_en ? 1U : 0U,
				       hw_hotplug_en ? 1U : 0U,
				       policy_hotplug ? 1U : 0U,
				       match ? "VERIFIED" : "MISMATCH");
				break;
			}
			cap_off = (uint8_t)((cap_hdr >> 8) & 0xFCU);
		}
		if (!found)
			skipped++;
	}

	printk(BIOS_INFO,
	       "[openSFI-CB-RAM] PCIe HW Cross-Check Summary: verified=%u mismatch=%u skipped=%u\n",
	       verified, mismatch, skipped);
}

static const XFERLIST_HEADER *opensfi_cb_transfer_list(void)
{
	const struct cbmem_entry *entry = cbmem_entry_find(CBMEM_ID_OPENSFI_TL);
	const XFERLIST_HEADER *tl;
	uint64_t size;

	if (entry == NULL) {
		printk(BIOS_WARNING, "[openSFI-CB-RAM] CBMEM_ID_OPENSFI_TL not found\n");
		return NULL;
	}

	tl = cbmem_entry_start(entry);
	size = cbmem_entry_size(entry);
	if (size > UINT32_MAX || XferListValidate(tl, (uint32_t)size) != SFI_SUCCESS) {
		printk(BIOS_ERR, "[openSFI-CB-RAM] Transfer List @ %p failed validation\n", tl);
		return NULL;
	}
	return tl;
}

static void opensfi_cb_ramstage_audit(void *unused)
{
	const XFERLIST_HEADER *tl;
	const SFI_STAGE_MANIFEST *manifest;
	XFERLIST_ITERATOR iter;
	uint32_t tag_id;
	const void *payload;
	uint32_t payload_size;
	uint32_t idx;

	(void)unused;

	tl = opensfi_cb_transfer_list();
	if (tl == NULL)
		return;

	manifest = GetSiliconStageManifest();
	printk(BIOS_INFO, "\n==================== [openSFI-CB-RAM] TRANSFER LIST AUDIT ====================\n");
	printk(BIOS_INFO,
	       "  HostFW=coreboot  Target=%s  Sig=0x%08x  Ver=%u  Used=%u/%u B  Checksum=0x%02x (VALID)\n",
	       (manifest && manifest->TargetName) ? manifest->TargetName : "unknown",
	       tl->Signature, tl->Version, tl->UsedSize, tl->TotalSize, tl->Checksum);
	printk(BIOS_INFO, "  Idx  TagID   Namespace  Name                    Bytes\n");
	printk(BIOS_INFO, "  ---  ------  ---------  ----------------------  -----\n");

	idx = 0U;
	if (XferListIterInit(tl, &iter) == SFI_SUCCESS) {
		while (XferListIterNext(&iter, &tag_id, &payload, &payload_size)) {
			printk(BIOS_INFO, "  %3u  0x%04x  %-9s  %-22s  %5u\n",
			       idx, tag_id, cb_tag_ns(tag_id), cb_tag_name(tag_id), payload_size);
			idx++;
		}
	}

	if (XferListIterInit(tl, &iter) == SFI_SUCCESS) {
		while (XferListIterNext(&iter, &tag_id, &payload, &payload_size)) {
			if (tag_id == XFERLIST_TAG_UPCI_PROVENANCE &&
			    payload_size >= sizeof(XFERLIST_UPCI_PROVENANCE_DESC)) {
				XFERLIST_UPCI_PROVENANCE_DESC prov;
				const char *rej;
				uint32_t key_id;
				uint32_t rb_floor;

				memcpy(&prov, payload, sizeof(prov));
				rej = "";
				if ((prov.Flags & XFERLIST_UPCI_FLAG_ROLLBACK_REJECT) != 0U)
					rej = " reject=ROLLBACK";
				else if ((prov.Flags & XFERLIST_UPCI_FLAG_REVOKED_KEY_REJECT) != 0U)
					rej = " reject=REVOKED_KEY";
				else if ((prov.Flags & XFERLIST_UPCI_FLAG_UNKNOWN_KEY_REJECT) != 0U)
					rej = " reject=UNKNOWN_KEY";
				else if ((prov.Flags & XFERLIST_UPCI_FLAG_UNSIGNED_REJECT) != 0U)
					rej = " reject=UNSIGNED";
				else if ((prov.Flags & XFERLIST_UPCI_FLAG_BAD_SIG_REJECT) != 0U)
					rej = " reject=BAD_SIG";
				key_id   = (prov.Flags & XFERLIST_UPCI_KEY_ID_MASK) >> XFERLIST_UPCI_KEY_ID_SHIFT;
				rb_floor = (prov.Flags & XFERLIST_UPCI_RB_FLOOR_MASK) >> XFERLIST_UPCI_RB_FLOOR_SHIFT;
				printk(BIOS_INFO,
				       "[openSFI-CB-RAM] UPCI Provenance: source=%s board=%s schema=0x%08x wire_bytes=%u tags=%u crc32=0x%08x auth=%s tier=%s%s",
				       cb_upci_source(prov.PolicySource), prov.BoardName,
				       prov.SchemaVersion, prov.WireLength, prov.TagCount, prov.WireCrc32,
				       ((prov.Flags & XFERLIST_UPCI_FLAG_AUTHENTICATED) != 0U) ? "ED25519" : "UNSIGNED",
				       ((prov.Flags & XFERLIST_UPCI_FLAG_TIER1_HYBRID) != 0U) ? "TIER1_HYBRID" : "TIER2_CANONICAL",
				       rej);
				if (key_id != 0U)
					printk(BIOS_INFO, " key_id=%u", key_id);
				if ((prov.Flags & XFERLIST_UPCI_FLAG_NV_ROLLBACK_ACTIVE) != 0U)
					printk(BIOS_INFO, " nv_rb=ACTIVE(floor=%u)", rb_floor);
				printk(BIOS_INFO, "\n");
			} else if (tag_id == XFERLIST_TAG_NUMA_AFFINITY &&
				   payload_size >= sizeof(XFERLIST_NUMA_AFFINITY_DESC)) {
				XFERLIST_NUMA_AFFINITY_DESC numa;

				memcpy(&numa, payload, sizeof(numa));
				printk(BIOS_INFO,
				       "[openSFI-CB-RAM] NUMA Affinity: domain=%u type=%u base=0x%016llx len=0x%016llx (%llu MiB)\n",
				       numa.ProximityDomain, numa.DomainType,
				       (unsigned long long)numa.BaseAddress,
				       (unsigned long long)numa.Length,
				       (unsigned long long)(numa.Length >> 20));
			} else if (tag_id == XFERLIST_TAG_LOG &&
				   payload_size > sizeof(XFERLIST_LOG_HEADER)) {
				XFERLIST_LOG_HEADER lhdr;

				memcpy(&lhdr, payload, sizeof(lhdr));
				printk(BIOS_INFO,
				       "[openSFI-CB-RAM] Log[%u]: %s\n",
				       lhdr.Instance, (const char *)payload + sizeof(lhdr));
			} else if (tag_id >= XFERLIST_TAG_VENDOR_MIN &&
				   tag_id <= XFERLIST_TAG_VENDOR_MAX &&
				   payload_size >= sizeof(UPCI_WIRE_VENDOR_EXT_HEADER)) {
				UPCI_WIRE_VENDOR_EXT_HEADER vext;

				memcpy(&vext, payload, sizeof(vext));
				printk(BIOS_INFO,
				       "[openSFI-CB-RAM] Vendor Extension (0x%04x): vendor_id=0x%04x subtype=%u payload_bytes=%u\n",
				       tag_id, vext.PciVendorID, vext.SubType, vext.DataLength);
			} else if (tag_id == XFERLIST_TAG_RESOURCE_DESCRIPTOR &&
				   payload_size >= sizeof(XFERLIST_RESOURCE_DESCRIPTOR)) {
				XFERLIST_RESOURCE_DESCRIPTOR res;

				memcpy(&res, payload, sizeof(res));
				printk(BIOS_INFO,
				       "[openSFI-CB-RAM] Resource: type=%u base=0x%016llx len=0x%016llx (%llu MiB)\n",
				       res.Type,
				       (unsigned long long)res.PhysicalStart,
				       (unsigned long long)res.ResourceLength,
				       (unsigned long long)(res.ResourceLength >> 20));
			} else if (tag_id == XFERLIST_TAG_CPU_TOPOLOGY &&
				   payload_size >= sizeof(XFERLIST_CPU_TOPOLOGY_HEADER)) {
				XFERLIST_CPU_TOPOLOGY_HEADER cpu;

				memcpy(&cpu, payload, sizeof(cpu));
				printk(BIOS_INFO,
				       "[openSFI-CB-RAM] CPU Topology: arch=%s cpus=%u sockets=%u cores=%u\n",
				       (cpu.Arch == XFERLIST_CPU_ARCH_ARM64) ? "ARM64" : "x86_64",
				       cpu.NumCpus, cpu.Sockets, cpu.CoresPerCluster);
			} else if (tag_id == XFERLIST_TAG_PCIE_TOPOLOGY &&
				   payload_size >= sizeof(XFERLIST_PCIE_TOPOLOGY_HEADER)) {
				XFERLIST_PCIE_TOPOLOGY_HEADER pcie;
				const uint8_t *pbytes;
				uint32_t pi;

				memcpy(&pcie, payload, sizeof(pcie));
				printk(BIOS_INFO,
				       "[openSFI-CB-RAM] PCIe Topology: seg=%u bus=%u..%u ecam=0x%llx (0x%llx) ports=%u\n",
				       pcie.Segment, pcie.StartBus, pcie.EndBus,
				       (unsigned long long)pcie.EcamBase,
				       (unsigned long long)pcie.EcamSize,
				       pcie.PortCount);
				pbytes = (const uint8_t *)payload + sizeof(pcie);
				for (pi = 0U;
				     pi < pcie.PortCount &&
				     sizeof(pcie) + (pi + 1U) * sizeof(XFERLIST_PCIE_ROOT_PORT_DESC) <= payload_size;
				     pi++) {
					XFERLIST_PCIE_ROOT_PORT_DESC port;

					memcpy(&port, pbytes + pi * sizeof(port), sizeof(port));
					printk(BIOS_INFO,
					       "  Port[%u] %04x:%02x:%02x.%u name=%s slot=%u gen%u x%u pwr=%umW flags=0x%02x%s\n",
					       port.PortIndex, port.Segment, port.Bus, port.Device, port.Function,
					       port.SlotDesignation, port.PhysicalSlotNumber,
					       port.MaxSpeedGen, port.MaxLinkWidth, port.SlotPowerLimitMw,
					       port.Flags,
					       (port.Flags & XFERLIST_PCIE_PORT_FLAG_CXL) ? " [CXL]" : "");
				}
			} else if (tag_id == XFERLIST_TAG_SMBIOS_RECORD &&
				   payload_size >= sizeof(OPENSFI_SMBIOS_TYPE17_BODY)) {
				OPENSFI_SMBIOS_TYPE17_BODY t17;

				memcpy(&t17, payload, sizeof(t17));
				printk(BIOS_INFO,
				       "[openSFI-CB-RAM] Ready SMBIOS Type %u record (%u B): size_mb=%u speed=%uMT/s\n",
				       t17.Header.Type, payload_size,
				       (t17.Size == 0x7FFFU) ? t17.ExtendedSize : t17.Size,
				       t17.Speed);
			} else if (tag_id == XFERLIST_TAG_ACPI_TABLE_AGGREGATE &&
				   payload_size >= sizeof(OPENSFI_ACPI_HEADER)) {
				OPENSFI_ACPI_HEADER acpi;
				char sig[5];
				char oem[7];
				bool csum_ok;

				memcpy(&acpi, payload, sizeof(acpi));
				memcpy(sig, &acpi.Signature, 4U);
				sig[4] = '\0';
				memcpy(oem, acpi.OemId, 6U);
				oem[6] = '\0';
				csum_ok = (acpi.Length <= payload_size) &&
					  (cb_sum8((const uint8_t *)payload, acpi.Length) == 0U);
				printk(BIOS_INFO,
				       "[openSFI-CB-RAM] Ready ACPI Table (0x0004): sig='%s' len=%u oem='%s' checksum=%s\n",
				       sig, acpi.Length, oem, csum_ok ? "VALID" : "INVALID");
			} else if (tag_id == XFERLIST_TAG_STAGE_TELEMETRY &&
				   payload_size >= sizeof(XFERLIST_STAGE_TELEMETRY_DESC)) {
				XFERLIST_STAGE_TELEMETRY_DESC tel;

				memcpy(&tel, payload, sizeof(tel));
				printk(BIOS_INFO,
				       "[openSFI-CB-RAM] Stage Telemetry: stage=%u (%s) iter=%u status=0x%llx elapsed=%llu us tl_used=%u B\n",
				       tel.StageID, cb_stage_name(tel.StageID), tel.Iteration,
				       (unsigned long long)tel.Status,
				       (unsigned long long)tel.DurationUs,
				       tel.TransferListUsedBytes);
			}
		}
	}

	cb_crosscheck_pcie(tl);
	printk(BIOS_INFO, "==============================================================================\n\n");
}

static void opensfi_cb_ramstage_handoff(void *unused)
{
	SFI_INPUT_ENVELOPE in_env;
	SFI_OUTPUT_ENVELOPE out_env;
	struct stopwatch sw;
	SFIStatus st;

	(void)unused;

	memset(&in_env, 0, sizeof(in_env));
	memset(&out_env, 0, sizeof(out_env));
	in_env.StructVersion  = SFI_ENVELOPE_VERSION_1;
	in_env.TotalSize      = (uint32_t)sizeof(in_env);
	in_env.OutputCapacity = (uint32_t)sizeof(out_env);

	stopwatch_init(&sw);
	st = InitializeSilicon(&in_env, &out_env, SFI_STAGE_PREPARE_FOR_OS_HANDOFF);
	printk(BIOS_INFO, "[openSFI-CB-RAM] PREPARE_FOR_OS_HANDOFF: status=0x%llx (%lld us)\n",
	       (unsigned long long)st, stopwatch_duration_usecs(&sw));

	stopwatch_init(&sw);
	st = ExecutePostSiliconInitOp(NULL, NULL, SFI_POST_INIT_OP_SMM_LOCK);
	printk(BIOS_INFO, "[openSFI-CB-RAM] ExecutePostSiliconInitOp(SMM_LOCK): status=0x%llx (%lld us)\n",
	       (unsigned long long)st, stopwatch_duration_usecs(&sw));

	stopwatch_init(&sw);
	st = ExecutePostSiliconInitOp(NULL, NULL, SFI_POST_INIT_OP_END_OF_POST);
	printk(BIOS_INFO, "[openSFI-CB-RAM] ExecutePostSiliconInitOp(END_OF_POST): status=0x%llx (%lld us)\n",
	       (unsigned long long)st, stopwatch_duration_usecs(&sw));
}

int opensfi_cb_write_smbios(struct device *dev, int *handle, unsigned long *current);

int opensfi_cb_write_smbios(struct device *dev, int *handle, unsigned long *current)
{
	const XFERLIST_HEADER *tl;
	XFERLIST_ITERATOR iter;
	uint32_t tag_id;
	const void *payload;
	uint32_t payload_size;
	int total_len;
	uint16_t rec_idx;

	(void)dev;
	total_len = 0;
	rec_idx = 0U;

	tl = opensfi_cb_transfer_list();
	if (tl == NULL)
		return 0;

	if (XferListIterInit(tl, &iter) != SFI_SUCCESS)
		return 0;

	while (XferListIterNext(&iter, &tag_id, &payload, &payload_size)) {
		OPENSFI_SMBIOS_HEADER hdr;
		uint8_t *dst;

		if (tag_id != XFERLIST_TAG_SMBIOS_RECORD)
			continue;
		if (payload_size < sizeof(OPENSFI_SMBIOS_HEADER) + 2U)
			continue;

		memcpy(&hdr, payload, sizeof(hdr));
		if (hdr.Length < sizeof(OPENSFI_SMBIOS_HEADER) ||
		    (uint32_t)hdr.Length + 2U > payload_size)
			continue;

		dst = (uint8_t *)(*current);
		memcpy(dst, payload, payload_size);

		/* Assign deterministic non-colliding handle while advancing
		 * coreboot's SMBIOS structure count. */
		hdr.Handle = (uint16_t)(0x1700U + rec_idx);
		memcpy(dst, &hdr, sizeof(hdr));

		*current += payload_size;
		(*handle)++;
		total_len += (int)payload_size;
		rec_idx++;

		printk(BIOS_INFO,
		       "[openSFI-CB-RAM] Installed ready SMBIOS Type %u record (handle=0x%04x, %u B)\n",
		       hdr.Type, hdr.Handle, payload_size);
	}

	/* Synthesize SMBIOS Type 9 (System Slots) from semantic 0x1007 PCIe fragment */
	if (XferListIterInit(tl, &iter) == SFI_SUCCESS) {
		while (XferListIterNext(&iter, &tag_id, &payload, &payload_size)) {
			XFERLIST_PCIE_TOPOLOGY_HEADER pcie_hdr;
			const uint8_t *port_bytes;
			uint32_t pi;

			if (tag_id != XFERLIST_TAG_PCIE_TOPOLOGY ||
			    payload_size < sizeof(pcie_hdr))
				continue;

			memcpy(&pcie_hdr, payload, sizeof(pcie_hdr));
			port_bytes = (const uint8_t *)payload + sizeof(pcie_hdr);
			for (pi = 0U;
			     pi < pcie_hdr.PortCount &&
			     sizeof(pcie_hdr) + (pi + 1U) * sizeof(XFERLIST_PCIE_ROOT_PORT_DESC) <= payload_size;
			     pi++) {
				XFERLIST_PCIE_ROOT_PORT_DESC port;
				uint8_t t9_buf[128];
				uint32_t t9_len;
				uint16_t t9_handle;

				memcpy(&port, port_bytes + pi * sizeof(port), sizeof(port));
				t9_len = 0U;
				t9_handle = (uint16_t)(0x0900U + pi);
				if (OpenSfiBuildSmbiosType9FromPort(&port, t9_handle, t9_buf,
								    (uint32_t)sizeof(t9_buf),
								    &t9_len) != SFI_SUCCESS)
					continue;

				memcpy((void *)(*current), t9_buf, t9_len);
				*current += t9_len;
				(*handle)++;
				total_len += (int)t9_len;

				printk(BIOS_INFO,
				       "[openSFI-CB-RAM] Synthesized SMBIOS Type 9 from 0x1007 (%s, slot=%u, %s, handle=0x%04x, %u B)\n",
				       port.SlotDesignation,
				       port.PhysicalSlotNumber,
				       ((port.Flags & XFERLIST_PCIE_PORT_FLAG_ENABLED) != 0U) ? "Available" : "Unavailable",
				       t9_handle,
				       t9_len);
			}
		}
	}

	return total_len;
}

unsigned long opensfi_cb_write_acpi_tables(const struct device *dev,
					   unsigned long current,
					   acpi_rsdp_t *rsdp);

unsigned long opensfi_cb_write_acpi_tables(const struct device *dev,
					   unsigned long current,
					   acpi_rsdp_t *rsdp)
{
	const XFERLIST_HEADER *tl;
	XFERLIST_ITERATOR iter;
	uint32_t tag_id;
	const void *payload;
	uint32_t payload_size;

	(void)dev;

	tl = opensfi_cb_transfer_list();
	if (tl == NULL)
		return current;

	if (XferListIterInit(tl, &iter) != SFI_SUCCESS)
		return current;

	while (XferListIterNext(&iter, &tag_id, &payload, &payload_size)) {
		OPENSFI_ACPI_HEADER acpi;
		char sig[5];
		void *dst;

		if (tag_id != XFERLIST_TAG_ACPI_TABLE_AGGREGATE ||
		    payload_size < sizeof(OPENSFI_ACPI_HEADER))
			continue;

		memcpy(&acpi, payload, sizeof(acpi));
		if (acpi.Length > payload_size ||
		    cb_sum8((const uint8_t *)payload, acpi.Length) != 0U)
			continue;

		/* coreboot owns the primary MCFG table; install supplemental ready
		 * silicon ACPI tables such as CXL CEDT. */
		if (acpi.Signature == 0x4746434DU)
			continue;

		current = ALIGN_UP(current, 16);
		dst = (void *)current;
		memcpy(dst, payload, acpi.Length);
		acpi_add_table(rsdp, dst);
		current += acpi.Length;

		memcpy(sig, &acpi.Signature, 4U);
		sig[4] = '\0';
		printk(BIOS_INFO,
		       "[openSFI-CB-RAM] Installed ready ACPI Table '%s' (%u B) @ %p\n",
		       sig, acpi.Length, dst);
	}

	/* Synthesize dynamic ACPI AML SSDT ('SFIPCIE ') from 0x1007 + 0x1009 */
	{
		XFERLIST_UPCI_PROVENANCE_DESC prov;
		bool has_prov;
		OPENSFI_ACPI_SLOT_ENTRY slots[16];
		uint32_t slot_count;
		uint32_t ssdt_len;
		void *dst;

		memset(&prov, 0, sizeof(prov));
		has_prov = false;
		slot_count = 0U;
		if (XferListIterInit(tl, &iter) == SFI_SUCCESS) {
			while (XferListIterNext(&iter, &tag_id, &payload, &payload_size)) {
				if (tag_id == XFERLIST_TAG_UPCI_PROVENANCE &&
				    payload_size >= sizeof(prov)) {
					memcpy(&prov, payload, sizeof(prov));
					has_prov = true;
				} else if (tag_id == XFERLIST_TAG_PCIE_TOPOLOGY &&
					   payload_size >= sizeof(XFERLIST_PCIE_TOPOLOGY_HEADER)) {
					XFERLIST_PCIE_TOPOLOGY_HEADER pcie_hdr;
					const uint8_t *pbytes;
					uint32_t pi;

					memcpy(&pcie_hdr, payload, sizeof(pcie_hdr));
					pbytes = (const uint8_t *)payload + sizeof(pcie_hdr);
					for (pi = 0U;
					     pi < pcie_hdr.PortCount &&
					     slot_count < 16U &&
					     sizeof(pcie_hdr) + (pi + 1U) * sizeof(XFERLIST_PCIE_ROOT_PORT_DESC) <= payload_size;
					     pi++) {
						XFERLIST_PCIE_ROOT_PORT_DESC port;

						memcpy(&port, pbytes + pi * sizeof(port), sizeof(port));
						if (port.Segment == 0U && port.Bus == 0U) {
							memset(&slots[slot_count], 0, sizeof(slots[slot_count]));
							memcpy(&slots[slot_count].Port, &port, sizeof(port));
							slot_count++;
						}
					}
				}
			}
		}

		if (has_prov || slot_count > 0U) {
			current = ALIGN_UP(current, 16);
			dst = (void *)current;
			ssdt_len = 0U;
			if (OpenSfiBuildAcpiPcieSlotsSsdt(
				    "\\_SB.PCI0",
				    slots,
				    slot_count,
				    has_prov ? &prov : NULL,
				    OPENSFI_ACPI_SSDT_DEFINE_DEVICES,
				    (uint8_t *)dst,
				    8192U,
				    &ssdt_len) == SFI_SUCCESS &&
			    ssdt_len > sizeof(OPENSFI_ACPI_HEADER)) {
				acpi_add_table(rsdp, dst);
				current += ssdt_len;
				printk(BIOS_INFO,
				       "[openSFI-CB-RAM] Synthesized & installed dynamic ACPI SSDT 'SFIPCIE ' (%u B, slots=%u) @ %p\n",
				       ssdt_len, slot_count, dst);
			}
		}

		/* Synthesize dynamic ACPI AML SSDT ('SFIPERIP') from 0x100B + 0x100C + 0x2000+ */
		current = ALIGN_UP(current, 16);
		dst = (void *)current;
		ssdt_len = 0U;
		if (OpenSfiBuildAcpiBoardPeripheralsSsdt(
			    tl,
			    (uint8_t *)dst,
			    8192U,
			    &ssdt_len) == SFI_SUCCESS &&
		    ssdt_len > sizeof(OPENSFI_ACPI_HEADER)) {
			acpi_add_table(rsdp, dst);
			current += ssdt_len;
			printk(BIOS_INFO,
			       "[openSFI-CB-RAM] Synthesized & installed dynamic ACPI SSDT 'SFIPERIP' (%u B) @ %p\n",
			       ssdt_len, dst);
		}
	}

	return current;
}

BOOT_STATE_INIT_ENTRY(BS_POST_DEVICE, BS_ON_EXIT, opensfi_cb_ramstage_audit, NULL);
BOOT_STATE_INIT_ENTRY(BS_PAYLOAD_LOAD, BS_ON_ENTRY, opensfi_cb_ramstage_handoff, NULL);
