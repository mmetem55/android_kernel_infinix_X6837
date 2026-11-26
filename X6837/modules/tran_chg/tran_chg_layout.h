/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Field offsets tran_chg uses inside objects owned by other drivers.
 *
 * tran_chg.ko was built against the Transsion 5.10 kernel, where struct
 * mtk_charger (MediaTek charger framework) carries Transsion specific fields
 * that do not exist in the in-tree mtk_charger_framework, and the structure
 * is laid out differently there.  The binary reaches into it by byte offset,
 * so the accesses are kept as offsets here.  Names describe what the code
 * does with the field; they are not vendor names.
 *
 * The mtk_charger fields are resolved through offsetof() on the in-tree
 * struct mtk_charger, which carries the Transsion additions (struct tran_chg_ext).
 */

#ifndef TRAN_CHG_LAYOUT_H
#define TRAN_CHG_LAYOUT_H

#include <linux/stddef.h>
#include <linux/types.h>
#include "mtk_charger.h"

#define TRAN_MC(info, type, off)	(*(type *)((u8 *)(info) + (off)))

/* struct mtk_charger: resolved against the in-tree layout */
#define MC_PDEV			offsetof(struct mtk_charger, pdev)
#define MC_CHG_CURRENT		offsetof(struct mtk_charger, chg_data[CHG1_SETTING].input_current_limit)
#define MC_CHG_CURRENT_SC	offsetof(struct mtk_charger, chg_data[CHG1_SETTING].charging_current_limit)
#define MC_DCS_EN		offsetof(struct mtk_charger, config)
#define MC_DCS_RATIO		offsetof(struct mtk_charger, tran.dual_chg_ratio)
#define MC_GAUGE_PSY		offsetof(struct mtk_charger, bat_psy)
#define MC_CHR_TYPE		offsetof(struct mtk_charger, chr_type)
#define MC_CV_DATA		offsetof(struct mtk_charger, algo.algo_data)
#define MC_JEITA_BASE_CUR	offsetof(struct mtk_charger, data.ac_charger_current)
#define MC_TA_CURRENT		offsetof(struct mtk_charger, tran.ta_ac_charger_current)
#define MC_DCS_FLAG		offsetof(struct mtk_charger, tran.pd_above_18w_support)
#define MC_SW_JEITA_EN		offsetof(struct mtk_charger, enable_sw_jeita)
#define MC_SW_JEITA_SM		offsetof(struct mtk_charger, sw_jeita.sm)
#define MC_ALG			offsetof(struct mtk_charger, alg)
#define MC_MAX_ALG		MAX_ALG_NO

#define MC_CV_TOPOFF		0x3c	/* pcharger_data.topoff_voltage */

/* private data (chg_alg_device->driver_data) of charging algorithm id 4 */
#define TRAN_ALG_ID_PD		4
#define AD_ICL			0x0e0	/* int */
#define AD_LIMIT0		0x0b0	/* u32, written by tran_chg */
#define AD_LIMIT1		0x0b4	/* int, written by tran_chg */
#define AD_VBUS_REQ		0x0c8	/* int */
#define AD_VBUS_MAX		0x20c	/* int */
#define AD_PDO_IDX		0x0f4	/* u8, selected PDO, < 10 */
#define AD_PDO_MV		0x104	/* int[10] */
#define AD_PDO_MA		0x154	/* int[10] */
#define AD_FLAG			0x220	/* u8, set to 1 by tran_chg */

#endif /* TRAN_CHG_LAYOUT_H */
