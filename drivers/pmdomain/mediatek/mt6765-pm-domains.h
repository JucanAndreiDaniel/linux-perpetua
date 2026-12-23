/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef __SOC_MEDIATEK_MT6765_PM_DOMAINS_H
#define __SOC_MEDIATEK_MT6765_PM_DOMAINS_H

#include "mtk-pm-domains.h"
#include <dt-bindings/power/mt6765-power.h>

/*
 * MT6765 power domain support
 */

#define MT6765_TOP_AXI_PROT_EN_SET		0x2a0
#define MT6765_TOP_AXI_PROT_EN_CLR		0x2a4
#define MT6765_TOP_AXI_PROT_EN_STA1		0x228
#define MT6765_TOP_AXI_PROT_EN_1_SET		0x2a8
#define MT6765_TOP_AXI_PROT_EN_1_CLR		0x2ac
#define MT6765_TOP_AXI_PROT_EN_1_STA1		0x258
#define MT6765_SMI_COMMON_CLAMP			0x3c0
#define MT6765_SMI_COMMON_CLAMP_SET		0x3c4
#define MT6765_SMI_COMMON_CLAMP_CLR		0x3c8

#define MT6765_PROT(_mask)						\
	BUS_PROT_WR_IGN(INFRA, _mask, MT6765_TOP_AXI_PROT_EN_SET,	\
			MT6765_TOP_AXI_PROT_EN_CLR,			\
			MT6765_TOP_AXI_PROT_EN_STA1)
#define MT6765_PROT_1(_mask)						\
	BUS_PROT_WR_IGN(INFRA, _mask, MT6765_TOP_AXI_PROT_EN_1_SET,	\
			MT6765_TOP_AXI_PROT_EN_1_CLR,			\
			MT6765_TOP_AXI_PROT_EN_1_STA1)
#define MT6765_PROT_SMI(_mask)						\
	BUS_PROT_WR_IGN(SMI, _mask, MT6765_SMI_COMMON_CLAMP_SET,	\
			MT6765_SMI_COMMON_CLAMP_CLR,			\
			MT6765_SMI_COMMON_CLAMP)

static enum scpsys_bus_prot_block scpsys_bus_prot_blocks_mt6765[] = {
	BUS_PROT_BLOCK_INFRA, BUS_PROT_BLOCK_SMI
};

static const struct scpsys_domain_data scpsys_domain_data_mt6765[] = {
	[MT6765_POWER_DOMAIN_CONN] = {
		.name = "conn",
		.sta_mask = PWR_STATUS_CONN,
		.ctl_offs = 0x32c,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.bp_cfg = {
			MT6765_PROT(BIT(13)),
			MT6765_PROT_1(BIT(18)),
			MT6765_PROT(BIT(14) | BIT(16)),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_ACTIVE_WAKEUP,
	},
	[MT6765_POWER_DOMAIN_MM] = {
		.name = "mm",
		.sta_mask = PWR_STATUS_DISP,
		.ctl_offs = 0x30c,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			MT6765_PROT_1(BIT(19) | BIT(20)),
			MT6765_PROT_1(BIT(16) | BIT(17)),
			MT6765_PROT(BIT(10) | BIT(11)),
			MT6765_PROT(BIT(1) | BIT(2)),
		},
	},
	[MT6765_POWER_DOMAIN_MFG_ASYNC] = {
		.name = "mfg_async",
		.sta_mask = PWR_STATUS_MFG_ASYNC,
		.ctl_offs = 0x334,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
	},
	[MT6765_POWER_DOMAIN_ISP] = {
		.name = "isp",
		.sta_mask = PWR_STATUS_ISP,
		.ctl_offs = 0x308,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			MT6765_PROT_1(BIT(20)),
			MT6765_PROT_SMI(BIT(2)),
		},
	},
	[MT6765_POWER_DOMAIN_MFG] = {
		.name = "mfg",
		.sta_mask = PWR_STATUS_MFG,
		.ctl_offs = 0x338,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			MT6765_PROT(BIT(25)),
			MT6765_PROT(BIT(21) | BIT(22)),
		},
	},
	[MT6765_POWER_DOMAIN_MFG_CORE0] = {
		.name = "mfg_core0",
		.sta_mask = BIT(7),
		.ctl_offs = 0x34c,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
	},
	[MT6765_POWER_DOMAIN_CAM] = {
		.name = "cam",
		.sta_mask = BIT(25),
		.ctl_offs = 0x344,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.sram_pdn_bits = GENMASK(9, 8),
		.sram_pdn_ack_bits = GENMASK(13, 12),
		.bp_cfg = {
			MT6765_PROT_1(BIT(19) | BIT(21)),
			MT6765_PROT(BIT(20)),
			MT6765_PROT_SMI(BIT(3)),
		},
	},
	[MT6765_POWER_DOMAIN_VCODEC] = {
		.name = "vcodec",
		.sta_mask = BIT(26),
		.ctl_offs = 0x300,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
	},
	[MT6765_POWER_DOMAIN_MD] = {
		.name = "md",
		.sta_mask = BIT(0),
		.ctl_offs = 0x320,
		.pwr_sta_offs = 0x180,
		.pwr_sta2nd_offs = 0x184,
		.sram_pdn_bits = BIT(8),
		.sram_iso_offs = 0x394,
		.sram_iso_mask = BIT(0),
		.ext_buck_iso_offs = 0x398,
		.ext_buck_iso_mask = BIT(0),
		.bp_cfg = {
			MT6765_PROT(BIT(7)),
			MT6765_PROT(BIT(3) | BIT(4)),
			MT6765_PROT_1(BIT(6)),
		},
		.caps = MTK_SCPD_EXT_BUCK_ISO | MTK_SCPD_KEEP_DEFAULT_OFF |
			MTK_SCPD_ACTIVE_WAKEUP,
	},
};

static const struct scpsys_soc_data mt6765_scpsys_data = {
	.domains_data = scpsys_domain_data_mt6765,
	.num_domains = ARRAY_SIZE(scpsys_domain_data_mt6765),
	.bus_prot_blocks = scpsys_bus_prot_blocks_mt6765,
	.num_bus_prot_blocks = ARRAY_SIZE(scpsys_bus_prot_blocks_mt6765),
};

#endif /* __SOC_MEDIATEK_MT6765_PM_DOMAINS_H */
