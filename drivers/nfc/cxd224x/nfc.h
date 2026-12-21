/* drivers/sharp/nfc/nfc.h (NFC Common Header)
 *
 * Copyright (C) 2015 SHARP CORPORATION
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

#ifndef NFC_H
#define NFC_H

/* DEBUG_LOG */
#if 0
#define DEBUG_NFC_DRV
#endif

/* SWITCH_DEBUG_PIN */
#if 0
#define DEBUG_NFC_DRV_PIN
#endif

#ifdef DEBUG_NFC_DRV
#define NFC_DRV_DBG_LOG(fmt, args...) printk(KERN_INFO "[NFC][%s]" fmt "\n", __func__, ## args)
#else
#define NFC_DRV_DBG_LOG(fmt, args...)
#endif
#define NFC_DRV_ERR_LOG(fmt, args...) printk(KERN_ERR  "[NFC][%s]ERR " fmt "\n", __func__, ## args)

#ifdef DEBUG_NFC_DRV
#if 0
#define	DBGLOG_TRACE(fmt, args...)    printk(KERN_INFO  "[NFC]" fmt, ## args)
#define	DBGLOG_NCI(fmt, args...)      printk(           "[NFC]" fmt, ## args)
#define	DBGLOG_DETAIL(fmt, args...)   printk(KERN_DEBUG "[NFC]" fmt, ## args)
#else
#define	DBGLOG_TRACE(fmt, args...)
#define	DBGLOG_NCI(fmt, args...)
#define	DBGLOG_DETAIL(fmt, args...)
#endif
#else
#define	DBGLOG_TRACE(fmt, args...)
#define	DBGLOG_NCI(fmt, args...)
#define	DBGLOG_DETAIL(fmt, args...)
#endif
#define DBGLOG_ERR(fmt, args...) printk(KERN_ERR  "[NFC][%s]ERR " fmt, __func__, ## args)

// #define CONFIG_CXD224X_NFC_VEN
#define CONFIG_CXD224X_NFC_RST
// #define CONFIG_CXD224X_PROBE_RST
// #define CONFIG_CXD224X_RST_USE_REGULATOR

#if defined(CONFIG_CXD224X_NFC_RST) || defined(CONFIG_CXD224X_NFC_RST_MODULE)
void cxd224x_dev_reset(void);
#endif

#endif /* NFC_H */
