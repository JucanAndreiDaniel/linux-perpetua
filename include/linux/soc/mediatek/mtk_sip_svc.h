/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (C) 2019 MediaTek Inc.
 */
#ifndef __MTK_SIP_SVC_H
#define __MTK_SIP_SVC_H

/* Error Code */
#define SIP_SVC_E_SUCCESS               0
#define SIP_SVC_E_NOT_SUPPORTED         -1
#define SIP_SVC_E_INVALID_PARAMS        -2
#define SIP_SVC_E_INVALID_RANGE         -3
#define SIP_SVC_E_PERMISSION_DENIED     -4

#ifdef CONFIG_ARM64
#define MTK_SIP_SMC_CONVENTION          ARM_SMCCC_SMC_64
#else
#define MTK_SIP_SMC_CONVENTION          ARM_SMCCC_SMC_32
#endif

#define MTK_SIP_SMC_CMD(fn_id) \
	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, MTK_SIP_SMC_CONVENTION, \
			   ARM_SMCCC_OWNER_SIP, fn_id)

/* Modem related SMC call */
#define MTK_SIP_KERNEL_CCCI_CONTROL	MTK_SIP_SMC_CMD(0x505)

/* Switch a CPU or cluster off that PSCI has stopped */
#define MTK_SIP_POWER_DOWN_CLUSTER	MTK_SIP_SMC_CMD(0x210)
#define MTK_SIP_POWER_DOWN_CORE		MTK_SIP_SMC_CMD(0x212)

/* The power management processor (SPM) */
#define MTK_SIP_SPM_SUSPEND_ARGS	MTK_SIP_SMC_CMD(0x220)
#define MTK_SIP_SPM_FIRMWARE_STATUS	MTK_SIP_SMC_CMD(0x221)
#define MTK_SIP_SPM_FW_LOADED		1
#define MTK_SIP_SPM_FW_RUNNING		2
#define MTK_SIP_SPM_PWR_CTRL_ARGS	MTK_SIP_SMC_CMD(0x224)
#define MTK_SIP_SPM_VCOREFS_ARGS	MTK_SIP_SMC_CMD(0x226)
#define MTK_SIP_SPM_ARGS		MTK_SIP_SMC_CMD(0x22a)

/* DVFSRC SMC calls */
#define MTK_SIP_DVFSRC_VCOREFS_CONTROL	MTK_SIP_SMC_CMD(0x506)

/* IOMMU related SMC call */
#define MTK_SIP_KERNEL_IOMMU_CONTROL	MTK_SIP_SMC_CMD(0x514)

#endif
