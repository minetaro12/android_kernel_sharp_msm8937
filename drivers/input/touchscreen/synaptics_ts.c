/* 
 *
 * Copyright (c) 2016, Synaptics. All rights reserved.
 * Copyright (c) 2016, Sharp. All rights reserved.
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

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/syscalls.h>
#include <linux/uaccess.h>
#include <linux/gpio.h>
#include <linux/of_gpio.h>
#include <linux/input.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/poll.h>
#include <linux/cdev.h>
#include <linux/jiffies.h>
#include <linux/irq.h>
#include <linux/of_irq.h>
#include <linux/wakelock.h>
#include <linux/slab.h>
#include <linux/interrupt.h>
#include <linux/hrtimer.h>
#include <linux/input/mt.h>
#include <linux/spi/spi.h>
#include <linux/regulator/consumer.h>
#include <linux/pm_qos.h>
#ifdef CONFIG_FB
#include <linux/notifier.h>
#include <linux/fb.h>
#endif

#ifdef CONFIG_SHARP_SMEM_CUST
#include <soc/qcom/sh_smem.h>
#endif

#include "synaptics_ts.h"


//==============================================================
/* -----------------------------------------------------------------------------------
 */
static DEFINE_MUTEX(synaptics_ts_ctrl_lock);
static DEFINE_MUTEX(synaptics_ts_loader_lock);

static DEFINE_MUTEX(synaptics_ts_proc_lock);

static DEFINE_MUTEX(synaptics_ts_wakeup_fail_touch_event_reject_lock);

/* -----------------------------------------------------------------------------------
 */
#define	TPS_MUTEX_LOG_LOCK(VALUE)		SYNAPTICS_TS_LOG_DBG_PRINT("mutex_lock:   -> (%s)\n",VALUE)
#define	TPS_MUTEX_LOG_UNLOCK(VALUE)		SYNAPTICS_TS_LOG_DBG_PRINT("mutex_unlock: <- (%s)\n",VALUE)

/* -----------------------------------------------------------------------------------
 */
struct synaptics_ts_rmi_spi*	gSynaptics_ts = NULL;

/* -----------------------------------------------------------------------------------
 */
typedef int (synaptics_ts_state_func)(struct synaptics_ts_rmi_spi *ts, int param);
struct synaptics_ts_state_func {
	synaptics_ts_state_func	*enter;
	synaptics_ts_state_func	*start;
	synaptics_ts_state_func	*stop;
	synaptics_ts_state_func	*sleep;
	synaptics_ts_state_func	*wakeup;
	synaptics_ts_state_func	*start_ldr;
	synaptics_ts_state_func	*start_tm;
	synaptics_ts_state_func	*stop_tm;
	synaptics_ts_state_func	*interrupt;
	synaptics_ts_state_func	*timeout;
};

/* -----------------------------------------------------------------------------------
 */
static void synaptics_ts_irq_proc(struct synaptics_ts_rmi_spi *ts, u8 dummy);
static void synaptics_ts_setsleep_proc(struct synaptics_ts_rmi_spi *ts, u8 sleep);
static void synaptics_ts_async_open_proc(struct synaptics_ts_rmi_spi *ts, u8 dummy);
static void synaptics_ts_async_close_proc(struct synaptics_ts_rmi_spi *ts, u8 dummy);
static void synaptics_ts_async_enable_proc(struct synaptics_ts_rmi_spi *ts, u8 dummy);
static void synaptics_ts_suspend_spi_wake_lock(struct synaptics_ts_rmi_spi *ts, u8 lock);
static void synaptics_ts_exec_suspend_pending_proc(struct synaptics_ts_rmi_spi *ts);
static void synaptics_ts_deter_suspend_spi_pending_proc_work_function(struct work_struct *work);

static irqreturn_t synaptics_ts_irq_handler(int irq, void *dev_id);
static irqreturn_t synaptics_ts_irq(int irq, void *dev_id);
static void synaptics_ts_work_tmof(struct work_struct *data);
static enum hrtimer_restart synaptics_ts_delayed_rezero_timer_function(struct hrtimer *timer);
static void synaptics_ts_rezero_delayed_work_function(struct work_struct *work);
static void synaptics_ts_delayed_rezero(struct synaptics_ts_rmi_spi *ts, unsigned long delay_us);
static void synaptics_ts_delayed_rezero_cancel(struct synaptics_ts_rmi_spi *ts);

static void synaptics_ts_rezero_handle(struct synaptics_ts_rmi_spi *ts, u8 event, u8 gs);
static void synaptics_ts_reset_startuptime(struct synaptics_ts_rmi_spi *ts);
static unsigned long synaptics_ts_check_startuptime(struct synaptics_ts_rmi_spi *ts);

static int synaptics_ts_map_construct(struct synaptics_ts_rmi_spi *ts, u8 func_check);

static int synaptics_ts_init_param(struct synaptics_ts_rmi_spi *ts);
static void synaptics_ts_standby_param(struct synaptics_ts_rmi_spi *ts);
static void synaptics_ts_clr_startup_err(struct synaptics_ts_rmi_spi *ts);
static void synaptics_ts_notify_startup(struct synaptics_ts_rmi_spi *ts, u8 err);
static void synaptics_ts_set_startmode(struct synaptics_ts_rmi_spi *ts, u8 mode);
static int synaptics_ts_get_startmode(struct synaptics_ts_rmi_spi *ts);
static void synaptics_ts_set_touch_info(struct synaptics_ts_rmi_spi *ts, u8 *buf, struct synaptics_ts_touch_info *info);
static void synaptics_ts_calc_notify(struct synaptics_ts_rmi_spi *ts, u8 *buf, struct synaptics_ts_touch_info *info, u8 *event);

static int synaptics_ts_tm_irqcheck(struct synaptics_ts_rmi_spi *ts);
static int synaptics_ts_tm_wait_attn(struct synaptics_ts_rmi_spi *ts);
static void synaptics_ts_tm_wakeup(struct synaptics_ts_rmi_spi *ts);
static void synaptics_ts_tm_cancel(struct synaptics_ts_rmi_spi *ts);
static int synaptics_ts_start_tm(struct synaptics_ts_rmi_spi *ts);
static void synaptics_ts_stop_tm(struct synaptics_ts_rmi_spi *ts);

static int synaptics_ts_irq_resuest(struct synaptics_ts_rmi_spi *ts);
static void synaptics_ts_irqtimer_start(struct synaptics_ts_rmi_spi *ts, long time_ms);
static void synaptics_ts_irqtimer_stop(struct synaptics_ts_rmi_spi *ts);

static int synaptics_ts_loader_irqclr(struct synaptics_ts_rmi_spi *ts);
#if defined( SYNAPTICS_TS_BOOT_FWUPDATE_ENABLE )
	int synaptics_ts_boot_fwupdate_enable_check(struct synaptics_ts_rmi_spi *ts);
#endif /* #if defined( SYNAPTICS_TS_BOOT_FWUPDATE_ENABLE ) */

static int synaptics_ts_fwupdate_enable(struct synaptics_ts_rmi_spi *ts);
static int synaptics_ts_loader_wait_attn(struct synaptics_ts_rmi_spi *ts);
static void synaptics_ts_loader_wakeup(struct synaptics_ts_rmi_spi *ts);
static int synaptics_ts_exit_bootloader(struct synaptics_ts_rmi_spi *ts);
static int state_change(struct synaptics_ts_rmi_spi *ts, int state);
static int synaptics_ts_statef_nop(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_cmn_error(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_cmn_stop(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_idle_start(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_idle_start_ldr(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_idle_int(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_waiwakeup_stop(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_waiwakeup_int(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_waiwakeup_tmo(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_state_waiready_stop(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_state_waiready_int(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_state_waiready_tmo(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_active_enter(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_active_stop(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_active_sleep(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_active_starttm(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_active_int(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_loader_enter(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_loader_stop(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_loader_int(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_fwtm_enter(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_fwtm_stop(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_fwtm_stoptm(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_fwtm_int(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_sleep_enter(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_sleep_wakeup(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_sleep_starttm(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_statef_sleep_int(struct synaptics_ts_rmi_spi *ts, int param);
static int synaptics_ts_rmi_open(struct input_dev *dev);
static void synaptics_ts_rmi_close(struct input_dev *dev);
static int synaptics_ts_init_internal_variables(struct synaptics_ts_rmi_spi *ts);
static void synaptics_ts_deinit_internal_variables(struct synaptics_ts_rmi_spi *ts);
static int synaptics_ts_init_inputdev(struct synaptics_ts_rmi_spi *ts, struct device *ctrl_dev_p, char *modalias);
static void synaptics_ts_deinit_inputdev(struct synaptics_ts_rmi_spi *ts);

/* -----------------------------------------------------------------------------------
 */
const static struct synaptics_ts_state_func state_idle = {
    .enter          = synaptics_ts_statef_nop,
    .start          = synaptics_ts_statef_idle_start,
    .stop           = synaptics_ts_statef_cmn_stop,
    .sleep          = synaptics_ts_statef_nop,
    .wakeup         = synaptics_ts_statef_nop,
    .start_ldr      = synaptics_ts_statef_idle_start_ldr,
    .start_tm       = synaptics_ts_statef_cmn_error,
    .stop_tm        = synaptics_ts_statef_cmn_error,
    .interrupt      = synaptics_ts_statef_idle_int,
    .timeout        = synaptics_ts_statef_nop
};

const static struct synaptics_ts_state_func state_waiwakeup = {
    .enter          = synaptics_ts_statef_nop,
    .start          = synaptics_ts_statef_nop,
    .stop           = synaptics_ts_statef_waiwakeup_stop,
    .sleep          = synaptics_ts_statef_nop,
    .wakeup         = synaptics_ts_statef_nop,
    .start_ldr      = synaptics_ts_statef_cmn_error,
    .start_tm       = synaptics_ts_statef_cmn_error,
    .stop_tm        = synaptics_ts_statef_cmn_error,
    .interrupt      = synaptics_ts_statef_waiwakeup_int,
    .timeout        = synaptics_ts_statef_waiwakeup_tmo
};

const static struct synaptics_ts_state_func state_waiready = {
    .enter          = synaptics_ts_statef_nop,
    .start          = synaptics_ts_statef_nop,
    .stop           = synaptics_ts_state_waiready_stop,
    .sleep          = synaptics_ts_statef_nop,
    .wakeup         = synaptics_ts_statef_nop,
    .start_ldr      = synaptics_ts_statef_cmn_error,
    .start_tm       = synaptics_ts_statef_cmn_error,
    .stop_tm        = synaptics_ts_statef_cmn_error,
    .interrupt      = synaptics_ts_state_waiready_int,
    .timeout        = synaptics_ts_state_waiready_tmo
};

const static struct synaptics_ts_state_func state_active = {
    .enter          = synaptics_ts_statef_active_enter,
    .start          = synaptics_ts_statef_nop,
    .stop           = synaptics_ts_statef_active_stop,
    .sleep          = synaptics_ts_statef_active_sleep,
    .wakeup         = synaptics_ts_statef_nop,
    .start_ldr      = synaptics_ts_statef_cmn_error,
    .start_tm       = synaptics_ts_statef_active_starttm,
    .stop_tm        = synaptics_ts_statef_cmn_error,
    .interrupt      = synaptics_ts_statef_active_int,
    .timeout        = synaptics_ts_statef_nop
};

const static struct synaptics_ts_state_func state_loader = {
    .enter          = synaptics_ts_statef_loader_enter,
    .start          = synaptics_ts_statef_nop,
    .stop           = synaptics_ts_statef_loader_stop,
    .sleep          = synaptics_ts_statef_nop,
    .wakeup         = synaptics_ts_statef_nop,
    .start_ldr      = synaptics_ts_statef_nop,
    .start_tm       = synaptics_ts_statef_cmn_error,
    .stop_tm        = synaptics_ts_statef_cmn_error,
    .interrupt      = synaptics_ts_statef_loader_int,
    .timeout        = synaptics_ts_statef_nop
};

const static struct synaptics_ts_state_func state_fwtm = {
    .enter          = synaptics_ts_statef_fwtm_enter,
    .start          = synaptics_ts_statef_nop,
    .stop           = synaptics_ts_statef_fwtm_stop,
    .sleep          = synaptics_ts_statef_nop,
    .wakeup         = synaptics_ts_statef_nop,
    .start_ldr      = synaptics_ts_statef_cmn_error,
    .start_tm       = synaptics_ts_statef_nop,
    .stop_tm        = synaptics_ts_statef_fwtm_stoptm,
    .interrupt      = synaptics_ts_statef_fwtm_int,
    .timeout        = synaptics_ts_statef_nop
};

const static struct synaptics_ts_state_func state_sleep = {
    .enter          = synaptics_ts_statef_sleep_enter,
    .start          = synaptics_ts_statef_nop,
    .stop           = synaptics_ts_statef_cmn_stop,
    .sleep          = synaptics_ts_statef_nop,
    .wakeup         = synaptics_ts_statef_sleep_wakeup,
    .start_ldr      = synaptics_ts_statef_cmn_error,
    .start_tm       = synaptics_ts_statef_sleep_starttm,
    .stop_tm        = synaptics_ts_statef_cmn_error,
    .interrupt      = synaptics_ts_statef_sleep_int,
    .timeout        = synaptics_ts_statef_nop
};

const static struct synaptics_ts_state_func *state_func_tbl[] = {
	&state_idle,
	&state_waiwakeup,
	&state_waiready,
	&state_active,
	&state_loader,
	&state_fwtm,
	&state_sleep,
};

typedef void (*synaptics_ts_deter_suspend_spi_pending_func_t)(struct synaptics_ts_rmi_spi*, u8);
static const synaptics_ts_deter_suspend_spi_pending_func_t SYNAPTICS_TS_SUSPEND_PENDING_FUNC_TBL[] = {
	synaptics_ts_irq_proc,						/**< SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_IRQ */
	synaptics_ts_setsleep_proc,					/**< SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_SETSLEEP */
	synaptics_ts_async_open_proc,				/**< SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_OPEN */
	synaptics_ts_async_close_proc,				/**< SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_CLOSE */
	synaptics_ts_async_enable_proc,				/**< SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_ENABLE */
};

/* -----------------------------------------------------------------------------------
 */
static void synaptics_ts_mutex_lock_ctrl(void)
{
	mutex_lock(&synaptics_ts_ctrl_lock);
}

static void synaptics_ts_mutex_unlock_ctrl(void)
{
	mutex_unlock(&synaptics_ts_ctrl_lock);
}

static void synaptics_ts_mutex_lock_loader(void)
{
	mutex_lock(&synaptics_ts_loader_lock);
}

static void synaptics_ts_mutex_unlock_loader(void)
{
	mutex_unlock(&synaptics_ts_loader_lock);
}

static void synaptics_ts_mutex_lock_proc(void)
{
	mutex_lock(&synaptics_ts_proc_lock);
}

static void synaptics_ts_mutex_unlock_proc(void)
{
	mutex_unlock(&synaptics_ts_proc_lock);
}

static void synaptics_ts_mutex_lock_wakeup_fail_touch_event_reject(void)
{
	mutex_lock(&synaptics_ts_wakeup_fail_touch_event_reject_lock);
}

static void synaptics_ts_mutex_unlock_wakeup_fail_touch_event_reject(void)
{
	mutex_unlock(&synaptics_ts_wakeup_fail_touch_event_reject_lock);
}

/* -----------------------------------------------------------------------------------
 */
static void synaptics_ts_system_set_sleep(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_device_sleep(ts->ctrl_dev_p);
}

static void synaptics_ts_system_set_wakeup(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_device_wakeup(ts->ctrl_dev_p);
}

/* -----------------------------------------------------------------------------------
 */
static void synaptics_ts_irq_proc(struct synaptics_ts_rmi_spi *ts, u8 dummy)
{
	synaptics_ts_wake_lock_idle(ts);

	synaptics_ts_mutex_lock_wakeup_fail_touch_event_reject();
	ts->wakeup_fail_touch_event_reject_rezero_exec = 0;
	synaptics_ts_mutex_unlock_wakeup_fail_touch_event_reject();

	request_event(ts, SYNAPTICS_TS_EVENT_INTERRUPT, 1);

	synaptics_ts_wake_unlock_idle(ts);
}

static void synaptics_ts_setsleep_proc(struct synaptics_ts_rmi_spi *ts, u8 sleep)
{
	if(sleep){
		synaptics_ts_func_request_sync(ts, SYNAPTICS_TS_FUNC_REQ_EVENT_LCD_OFF);
	}else{
		synaptics_ts_func_request_sync(ts, SYNAPTICS_TS_FUNC_REQ_EVENT_LCD_ON);
	}
}

static void synaptics_ts_async_open_proc(struct synaptics_ts_rmi_spi *ts, u8 dummy)
{
	synaptics_ts_func_request_async(ts, SYNAPTICS_TS_FUNC_REQ_EVENT_OPEN);
}

static void synaptics_ts_async_close_proc(struct synaptics_ts_rmi_spi *ts, u8 dummy)
{
	synaptics_ts_func_request_async(ts, SYNAPTICS_TS_FUNC_REQ_EVENT_CLOSE);
}

static void synaptics_ts_async_enable_proc(struct synaptics_ts_rmi_spi *ts, u8 dummy)
{
	synaptics_ts_func_request_async(ts, SYNAPTICS_TS_FUNC_REQ_EVENT_ENABLE);
}

static void synaptics_ts_suspend_spi_wake_lock(struct synaptics_ts_rmi_spi *ts, u8 lock)
{
	if(lock){
		if(ts->deter_suspend_spi.wake_lock_state == 0){
			ts->deter_suspend_spi.wake_lock_state = 1;
			wake_lock(&ts->deter_suspend_spi.wake_lock);
			pm_qos_update_request(&ts->deter_suspend_spi.pm_qos_lock_idle, SYNAPTICS_TS_QOS_LATENCY_DEF_VALUE);
		}
	}else{
		if(ts->deter_suspend_spi.wake_lock_state == 1){
			ts->deter_suspend_spi.wake_lock_state = 0;
			wake_unlock(&ts->deter_suspend_spi.wake_lock);
			pm_qos_update_request(&ts->deter_suspend_spi.pm_qos_lock_idle, PM_QOS_DEFAULT_VALUE);
		}
	}
}

static int synaptics_ts_check_suspend_state(struct synaptics_ts_rmi_spi *ts, int proc, u8 param)
{
	int ret = 0;

	synaptics_ts_mutex_lock_proc();
	if(ts->deter_suspend_spi.suspend){
		synaptics_ts_suspend_spi_wake_lock(ts, 1);
		ts->deter_suspend_spi.pending_info[proc].pending= 1;
		ts->deter_suspend_spi.pending_info[proc].param  = param;
		ret = 1;
	}else{
		ts->deter_suspend_spi.pending_info[proc].pending= 0;
		ret = 0;
	}

	if(proc == SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_OPEN ||
		proc == SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_ENABLE)
	{
		if(ts->deter_suspend_spi.pending_info[SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_CLOSE].pending){
			ts->deter_suspend_spi.pending_info[SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_CLOSE].pending = 0;
		}
	}else if(proc == SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_CLOSE){
		if(ts->deter_suspend_spi.pending_info[SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_OPEN].pending){
			ts->deter_suspend_spi.pending_info[SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_OPEN].pending  = 0;
		}
		if(ts->deter_suspend_spi.pending_info[SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_ENABLE].pending){
			ts->deter_suspend_spi.pending_info[SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_ENABLE].pending= 0;
		}
	}
	synaptics_ts_mutex_unlock_proc();
	return ret;
}

static void synaptics_ts_exec_suspend_pending_proc(struct synaptics_ts_rmi_spi *ts)
{
	cancel_work_sync(&ts->deter_suspend_spi.pending_proc_work);

	schedule_work(&ts->deter_suspend_spi.pending_proc_work);
}

static void synaptics_ts_deter_suspend_spi_pending_proc_work_function(struct work_struct *work)
{
	struct synaptics_ts_deter_suspend_spi *dss = container_of(work, struct synaptics_ts_deter_suspend_spi, pending_proc_work);
	struct synaptics_ts_rmi_spi *ts = container_of(dss, struct synaptics_ts_rmi_spi, deter_suspend_spi);
	int i;

	synaptics_ts_mutex_lock_proc();

	for(i = 0;i < SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_NUM;i++){
		if(ts->deter_suspend_spi.pending_info[i].pending){
			SYNAPTICS_TS_SUSPEND_PENDING_FUNC_TBL[i](ts, ts->deter_suspend_spi.pending_info[i].param);
			ts->deter_suspend_spi.pending_info[i].pending = 0;
		}
	}
	synaptics_ts_suspend_spi_wake_lock(ts, 0);

	synaptics_ts_mutex_unlock_proc();
}

static void synaptics_ts_set_suspend_state(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_mutex_lock_proc();
	ts->deter_suspend_spi.suspend = 1;
	synaptics_ts_mutex_unlock_proc();
}

static void synaptics_ts_clr_suspend_state(struct synaptics_ts_rmi_spi *ts)
{
	int i;
	int hold_process = 0;
	
	synaptics_ts_mutex_lock_proc();
	ts->deter_suspend_spi.suspend = 0;
	for(i = 0;i < SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_NUM;i++){
		if(ts->deter_suspend_spi.pending_info[i].pending){
			hold_process = 1;
			break;
		}
	}

	if(hold_process){
		synaptics_ts_exec_suspend_pending_proc(ts);
	}else{
		synaptics_ts_suspend_spi_wake_lock(ts, 0);
	}
	synaptics_ts_mutex_unlock_proc();

	synaptics_ts_mutex_lock_ctrl();
	if(ts->deter_suspend_spi.suspend_irq_detect != 0){
		if(ts->deter_suspend_spi.suspend_irq_state == SYNAPTICS_TS_IRQ_STATE_ENABLE){
			synaptics_ts_irq_enable(ts);
		}

		ts->deter_suspend_spi.suspend_irq_detect = 0;
	}
	synaptics_ts_mutex_unlock_ctrl();
}

/* -----------------------------------------------------------------------------------
 */
static irqreturn_t synaptics_ts_irq_handler(int irq, void *dev_id)
{
	return IRQ_WAKE_THREAD;
}

static irqreturn_t synaptics_ts_irq(int irq, void *dev_id)
{
	struct synaptics_ts_rmi_spi	*ts = dev_id;

	if(synaptics_ts_check_suspend_state(ts, SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_IRQ, 0) == 0){
		synaptics_ts_irq_proc(ts, 0);
	}else{
		synaptics_ts_mutex_lock_ctrl();
		ts->deter_suspend_spi.suspend_irq_state = ts->irq_mgr.state;
		ts->deter_suspend_spi.suspend_irq_wake_state = ts->irq_mgr.wake;
		ts->deter_suspend_spi.suspend_irq_detect = 1;
		synaptics_ts_irq_disable(ts);
		synaptics_ts_mutex_unlock_ctrl();
	}

	return IRQ_HANDLED;
}

/* -----------------------------------------------------------------------------------
 */
static void synaptics_ts_work_tmof(struct work_struct *data)
{
	struct delayed_work  *dw = container_of(data, struct delayed_work, work);
	struct synaptics_ts_rmi_spi *ts = container_of(dw, struct synaptics_ts_rmi_spi, tmo_check);

	request_event(ts, SYNAPTICS_TS_EVENT_TIMEOUT, 0);
}

static enum hrtimer_restart synaptics_ts_delayed_rezero_timer_function(struct hrtimer *timer)
{
	struct synaptics_ts_rmi_spi *ts = container_of(timer, struct synaptics_ts_rmi_spi, rezero_delayed_timer);

	schedule_work(&ts->rezero_delayed_work);
	return HRTIMER_NORESTART;
}

static void synaptics_ts_rezero_delayed_work_function(struct work_struct *work)
{
	struct synaptics_ts_rmi_spi *ts = container_of(work, struct synaptics_ts_rmi_spi, rezero_delayed_work);
	u8 rezero_exec = 0;
	int reset_exec = 0;
	int drv_state = SYNAPTICS_TS_STATE_IDLE;

	synaptics_ts_mutex_lock_ctrl();
	drv_state = ts->state_mgr.state;
	synaptics_ts_mutex_unlock_ctrl();

	if(drv_state != SYNAPTICS_TS_STATE_ACTIVE){
		ts->wakeup_touch_event_inhibit_state = 0;

		return;
	}

	synaptics_ts_mutex_lock_ctrl();

	rezero_exec = 1;

	ts->wakeup_touch_event_inhibit_state = 0;

	if(rezero_exec){
		synaptics_ts_rezero(ts);

		synaptics_ts_mutex_lock_wakeup_fail_touch_event_reject();
		ts->wakeup_fail_touch_event_reject_rezero_exec = 1;
		synaptics_ts_mutex_unlock_wakeup_fail_touch_event_reject();
	}

	synaptics_ts_mutex_unlock_ctrl();

	if(SYNAPTICS_TS_DYNAMIC_RESET_WHEN_WAKEUP_REZERO_ENABLE != 0){
		reset_exec = synaptics_ts_filter_dynamic_reset_wakeup_rezero_process(ts);
	}

	if(reset_exec != 0){
		ts->wakeup_touch_event_inhibit_state = 0;
	}
}

static void synaptics_ts_delayed_rezero(struct synaptics_ts_rmi_spi *ts, unsigned long delay_us)
{
	hrtimer_cancel(&ts->rezero_delayed_timer);
	hrtimer_start(&ts->rezero_delayed_timer, ktime_set(0, delay_us * 1000), HRTIMER_MODE_REL);
}

static void synaptics_ts_delayed_rezero_cancel(struct synaptics_ts_rmi_spi *ts)
{
	hrtimer_try_to_cancel(&ts->rezero_delayed_timer);
}

static void synaptics_ts_rezero(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_fwctl_rezero(ts);
	synaptics_ts_event_force_touchup(ts);
}

static void synaptics_ts_rezero_request(struct synaptics_ts_rmi_spi *ts, u8 request, u8 trigger)
{
	if(request & SYNAPTICS_TS_REZERO_REQUEST_WAKEUP_REZERO){
		ts->wakeup_touch_event_inhibit_state = 1;
		synaptics_ts_delayed_rezero(ts, SYNAPTICS_TS_SLEEP_OUT_WAIT_US);
	}
	if(request & SYNAPTICS_TS_REZERO_REQUEST_REZERO){
		synaptics_ts_rezero(ts);
	}
}

static void synaptics_ts_rezero_handle(struct synaptics_ts_rmi_spi *ts, u8 event, u8 gs)
{
}

static void synaptics_ts_set_startup_min_time(struct synaptics_ts_rmi_spi *ts, int time)
{
	ts->state_mgr.startup_min_time = time;
}

static void synaptics_ts_reset_startuptime(struct synaptics_ts_rmi_spi *ts)
{
	ts->state_mgr.starttime = jiffies + msecs_to_jiffies(ts->state_mgr.startup_min_time);
}

static unsigned long synaptics_ts_check_startuptime(struct synaptics_ts_rmi_spi *ts)
{
	unsigned long remainingtime;
	if(time_after(jiffies, ts->state_mgr.starttime)){
		return 0;
	}
	remainingtime = jiffies_to_msecs(ts->state_mgr.starttime - jiffies);
	if(remainingtime > ts->state_mgr.startup_min_time){
		remainingtime = ts->state_mgr.startup_min_time;
	}
	return remainingtime;
}

static int synaptics_ts_start(struct synaptics_ts_rmi_spi *ts)
{
	return request_event(ts, SYNAPTICS_TS_EVENT_START, 0);
}

static void synaptics_ts_shutdown(struct synaptics_ts_rmi_spi *ts)
{
	request_event(ts, SYNAPTICS_TS_EVENT_STOP, 0);
}

/* -----------------------------------------------------------------------------------
 */
static int synaptics_ts_map_construct(struct synaptics_ts_rmi_spi *ts, u8 func_check)
{
	int rc;
	rc = synaptics_ts_fwctl_map_construct(ts, func_check);

	return rc;
}

static void synaptics_ts_reset(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_device_reset(ts->rst_pin);
}

static void synaptics_ts_sleep(struct synaptics_ts_rmi_spi *ts, int on)
{
	if(on){
		synaptics_ts_delayed_rezero_cancel(ts);
		synaptics_ts_fwctl_set_doze(ts);

		synaptics_ts_fwctl_set_sleepmode_on(ts);

		if(SYNAPTICS_TS_SLEEP_IN_WAIT_MS > 0){
			msleep(SYNAPTICS_TS_SLEEP_IN_WAIT_MS);
		}
	}else{
		synaptics_ts_fwctl_set_active(ts);

		synaptics_ts_fwctl_set_sleepmode_off(ts);

		if(SYNAPTICS_TS_SLEEP_OUT_WAIT_MS > 0){
			msleep(SYNAPTICS_TS_SLEEP_OUT_WAIT_MS);
		}
	}
}

static int synaptics_ts_get_serial_number(struct synaptics_ts_rmi_spi *ts, u8 *buf)
{
	return synaptics_ts_fwctl_get_serial_number(ts, buf);
}

static u16 synaptics_ts_fwver(struct synaptics_ts_rmi_spi *ts)
{
	int rc;
	u16 ver = 0;
	u8 retry = 3;

	do{
		rc = synaptics_ts_fwctl_get_fwver(ts, &ver);
		if(rc == 0)	break;
	}while(retry-- > 0);

	return ver;
}

static u16 synaptics_ts_fwver_builtin(struct synaptics_ts_rmi_spi *ts)
{
	u16 ver = 0;

	ver = SYNAPTICS_TS_FWVER_NEWER;

	return ver;
}

static int synaptics_ts_fwsize_builtin(struct synaptics_ts_rmi_spi *ts)
{
	int size = 0;

	size = SYNAPTICS_TS_FWSIZE_NEWER;

	return size;
}

static unsigned char* synaptics_ts_fwdata_builtin(struct synaptics_ts_rmi_spi *ts)
{
	unsigned char *data = NULL;

	data = (unsigned char *)tps_fw_data;

	return data;
}

static int synaptics_ts_fwupdate_builtin_enable(struct synaptics_ts_rmi_spi *ts)
{
	u8 productid_buf[30] = {0};
	int ret;

	ret = synaptics_ts_fwctl_get_productid(ts, productid_buf);
	if((ret < 0) || (strncmp(productid_buf, SYNAPTICS_TS_PRODUCTID, strlen(SYNAPTICS_TS_PRODUCTID)) != 0) ){
		return 0;
	}
	return 1;
}

static int synaptics_ts_init_param(struct synaptics_ts_rmi_spi *ts)
{
	int rc;

	rc = synaptics_ts_fwctl_initparam(ts);
	SPI_ERR_CHECK(rc, err_exit);

	rc = synaptics_ts_fwctl_initparam_activemode(ts);
	SPI_ERR_CHECK(rc, err_exit);

	#if defined(SYNAPTICS_TS_DEF_MOISTURE_MODE_CONTROL_ENABLE)
		rc = synaptics_ts_fwctl_set_moisture_param(ts);
		SPI_ERR_CHECK(rc, err_exit);
	#endif /* SYNAPTICS_TS_DEF_MOISTURE_MODE_CONTROL_ENABLE */

	return 0;

err_exit:
	return -1;
}

static void synaptics_ts_standby_param(struct synaptics_ts_rmi_spi *ts)
{
	ts->wakeup_touch_event_inhibit_state = 0;

	synaptics_ts_sleep(ts, 1);
}

static void synaptics_ts_clr_startup_err(struct synaptics_ts_rmi_spi *ts)
{
	ts->state_mgr.starterr = SYNAPTICS_TS_STARTUP_SUCCESS;
}

static int synaptics_ts_wait_startup(struct synaptics_ts_rmi_spi *ts)
{
	wait_event_interruptible(ts->wait_start,
		ts->state_mgr.state == SYNAPTICS_TS_STATE_ACTIVE          ||
		ts->state_mgr.state == SYNAPTICS_TS_STATE_BOOTLOADER      ||
		ts->state_mgr.state == SYNAPTICS_TS_STATE_FWTESTMODE      ||
		ts->state_mgr.state == SYNAPTICS_TS_STATE_SLEEP           ||
		ts->state_mgr.starterr == SYNAPTICS_TS_STARTUP_FAILED);


	return ts->state_mgr.starterr;
}

static void synaptics_ts_notify_startup(struct synaptics_ts_rmi_spi *ts, u8 err)
{
	ts->state_mgr.starterr = err;
	wake_up_interruptible(&ts->wait_start);
}

static void synaptics_ts_set_startmode(struct synaptics_ts_rmi_spi *ts, u8 mode)
{
	ts->state_mgr.mode = mode;
}

static int synaptics_ts_get_startmode(struct synaptics_ts_rmi_spi *ts)
{
	return ts->state_mgr.mode;
}

static int synaptics_ts_get_fingermax(struct synaptics_ts_rmi_spi *ts)
{
	return synaptics_ts_fwctl_get_fingermax(ts);
}

/* -----------------------------------------------------------------------------------
 */
static int synaptics_ts_get_diff(unsigned short pos1, unsigned short pos2, unsigned long factor)
{
	int diff;
	diff = (pos1 * factor / 10000) - (pos2 * factor / 10000);
	return (diff >= 0)? diff : -diff;
}

static int synaptics_ts_get_fingerwidth(struct synaptics_ts_rmi_spi *ts, int num, struct synaptics_ts_touch_info *info)
{
	int w = (info->fingers[num].wx >= info->fingers[num].wy)? info->fingers[num].wx : info->fingers[num].wy;
	return w;
}

static void synaptics_ts_set_eventtype(u8 *event, u8 type)
{
	*event = type;
}

static void synaptics_ts_set_touch_info(struct synaptics_ts_rmi_spi *ts, u8 *buf, struct synaptics_ts_touch_info *info)
{
	int i;
	int fingerMax = synaptics_ts_get_fingermax(ts);
	u8* fingerInfo;
	int FingerNum = 0;

	for(i=0;i<fingerMax;i++){
		fingerInfo = synaptics_ts_fwctl_get_finger_info_buf(ts, i, fingerMax, buf);

		ts->fw_report_info.fingers[i].state	= synaptics_ts_fwctl_get_finger_state(ts, i, fingerMax, buf);
		ts->fw_report_info.fingers[i].x		= synaptics_ts_fwctl_get_finger_pos_x(ts, fingerInfo);
		ts->fw_report_info.fingers[i].y		= synaptics_ts_fwctl_get_finger_pos_y(ts, fingerInfo);
		ts->fw_report_info.fingers[i].wx	= synaptics_ts_fwctl_get_finger_wx(ts, fingerInfo);
		ts->fw_report_info.fingers[i].wy	= synaptics_ts_fwctl_get_finger_wy(ts, fingerInfo);
		ts->fw_report_info.fingers[i].z		= synaptics_ts_fwctl_get_finger_z(ts, fingerInfo);

		info->fingers[i].state	= ts->fw_report_info.fingers[i].state;
		info->fingers[i].x		= ts->fw_report_info.fingers[i].x;
		info->fingers[i].y		= ts->fw_report_info.fingers[i].y;
		info->fingers[i].wx		= ts->fw_report_info.fingers[i].wx;
		info->fingers[i].wy		= ts->fw_report_info.fingers[i].wy;
		info->fingers[i].z		= ts->fw_report_info.fingers[i].z;

		if(ts->fw_report_info.fingers[i].state != SYNAPTICS_TS_TOUCH_STATE_NO_TOUCH){
			FingerNum++;

			if(ts->fw_report_info.fingers[i].z == 0){
				ts->fw_report_info.fingers[i].z = 1;
				info->fingers[i].z = 1;
			}
		}
	}
	
	ts->fw_report_info.finger_num = FingerNum;
}


static void synaptics_ts_calc_notify(struct synaptics_ts_rmi_spi *ts, u8 *buf, struct synaptics_ts_touch_info *info, u8 *event)
{
	int i;
	int fingerMax = synaptics_ts_get_fingermax(ts);
	int numOfFingers = 0;
	int diff_x;
	int diff_y;

	synaptics_ts_set_eventtype(event, 0xff);
	synaptics_ts_set_touch_info(ts, buf, info);

	for (i = 0; i < fingerMax; i++) {
		if(info->fingers[i].state != SYNAPTICS_TS_TOUCH_STATE_NO_TOUCH){
			numOfFingers++;
		}
	}
	info->finger_num = numOfFingers;

	/* set event type */
	for(i = 0;i < fingerMax;i++){
		if(info->fingers[i].state != SYNAPTICS_TS_TOUCH_STATE_NO_TOUCH){
			if(ts->report_info.fingers[i].state != SYNAPTICS_TS_TOUCH_STATE_NO_TOUCH){
				diff_x = synaptics_ts_get_diff(info->fingers[i].x, ts->report_info.fingers[i].x, SYNAPTICS_TS_POS_SCALE_X(ts));
				diff_y = synaptics_ts_get_diff(info->fingers[i].y, ts->report_info.fingers[i].y, SYNAPTICS_TS_POS_SCALE_Y(ts));

				if((diff_x > 0) || (diff_y > 0)){
					synaptics_ts_set_eventtype(event, SYNAPTICS_TS_EVENT_DRAG);
				}
			}
		}

		if(info->fingers[i].state != ts->report_info.fingers[i].state){
			synaptics_ts_set_eventtype(event, SYNAPTICS_TS_EVENT_MTDU);
		}
	}

	synaptics_ts_fwctl_get_gesture(ts, fingerMax, buf, &info->gs1, &info->gs2);

	if(numOfFingers > 0){
		ts->poll_info.stop_count = 0;
		if(ts->touch_state.numOfFingers == 0){
			synaptics_ts_set_eventtype(event, SYNAPTICS_TS_EVENT_TD);
		}
		if(numOfFingers >= 2 && ts->touch_state.numOfFingers < 2){
			synaptics_ts_rezero_handle(ts, SYNAPTICS_TS_REZERO_HANDLE_EVENT_MTD, info->gs2);
		}
		synaptics_ts_rezero_handle(ts, SYNAPTICS_TS_REZERO_HANDLE_EVENT_TOUCH, info->gs2);
	}else{
		if(ts->touch_state.numOfFingers != 0){
			synaptics_ts_set_eventtype(event, SYNAPTICS_TS_EVENT_TU);
		}
		synaptics_ts_rezero_handle(ts, SYNAPTICS_TS_REZERO_HANDLE_EVENT_TOUCHUP, info->gs2);
	}
}


static void synaptics_ts_report_touch_on(struct synaptics_ts_rmi_spi *ts, int finger, int x, int y, int w, int wx, int wy, int z)
{
	int lcd_x;
	int lcd_y;

	if( (x == SYNAPTICS_TS_TOUCH_CANCEL_COORDINATES_X) && (y == SYNAPTICS_TS_TOUCH_CANCEL_COORDINATES_Y) ){
		lcd_x = x;
		lcd_y = y;
	}else{
		lcd_x = x * SYNAPTICS_TS_POS_SCALE_X(ts) / 10000;
		lcd_y = y * SYNAPTICS_TS_POS_SCALE_Y(ts) / 10000;
		if(lcd_x >= CONFIG_SYNAPTICS_TS_SY3000_LCD_SIZE_X){
			lcd_x = CONFIG_SYNAPTICS_TS_SY3000_LCD_SIZE_X - 1;
		}
		if(lcd_y >= CONFIG_SYNAPTICS_TS_SY3000_LCD_SIZE_Y){
			lcd_y = CONFIG_SYNAPTICS_TS_SY3000_LCD_SIZE_Y - 1;
		}
	}

	input_mt_slot(ts->input, finger);
	input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
	input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, (wx > wy ? wx : wy));
	input_report_abs(ts->input, ABS_MT_TOUCH_MINOR, (wx < wy ? wx : wy));
	input_report_abs(ts->input, ABS_MT_ORIENTATION, (wx > wy ? 1 : 0));
	input_report_abs(ts->input, ABS_MT_POSITION_X,  lcd_x);
	input_report_abs(ts->input, ABS_MT_POSITION_Y,  lcd_y);
	input_report_abs(ts->input, ABS_MT_PRESSURE,    z);
}

static void synaptics_ts_report_touch_off(struct synaptics_ts_rmi_spi *ts, int finger, int x, int y, int w, int wx, int wy, int z)
{
	input_mt_slot(ts->input, finger);
	input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
}

static void synaptics_ts_event_report(struct synaptics_ts_rmi_spi *ts, struct synaptics_ts_touch_info *info, u8 event)
{
	int	i;
	int fingerMax = synaptics_ts_get_fingermax(ts);

	for(i = 0;i < fingerMax;i++){
		if(info->fingers[i].state == SYNAPTICS_TS_TOUCH_STATE_FINGER){
			synaptics_ts_report_touch_on(ts, i,
								  info->fingers[i].x,
								  info->fingers[i].y,
								  synaptics_ts_get_fingerwidth(ts, i, info),
								  info->fingers[i].wx,
								  info->fingers[i].wy,
								  info->fingers[i].z);

		}else if(ts->report_info.fingers[i].state != SYNAPTICS_TS_TOUCH_STATE_NO_TOUCH){
			synaptics_ts_report_touch_off(ts, i,
								  info->fingers[i].x,
								  info->fingers[i].y,
								  synaptics_ts_get_fingerwidth(ts, i, info),
								  info->fingers[i].wx,
								  info->fingers[i].wy,
								  info->fingers[i].z);
		}
	}
	input_sync(ts->input);

	ts->touch_state.numOfFingers = info->finger_num;

	ts->diag.event = 1;
	memcpy(&ts->report_info, info, sizeof(ts->report_info));

	wake_up_interruptible(&ts->diag.wait);
}

static void synaptics_ts_event_force_touchup(struct synaptics_ts_rmi_spi *ts)
{
	int	i;
	int isEvent = 0;
	int fingerMax = synaptics_ts_get_fingermax(ts);

	for(i = 0;i < fingerMax;i++){
		if(ts->report_info.fingers[i].state != 0x00){
			isEvent = 1;
			synaptics_ts_report_touch_on(ts, i,
								  SYNAPTICS_TS_TOUCH_CANCEL_COORDINATES_X,
								  SYNAPTICS_TS_TOUCH_CANCEL_COORDINATES_Y,
								  synaptics_ts_get_fingerwidth(ts, i, &ts->report_info),
								  ts->report_info.fingers[i].wx,
								  ts->report_info.fingers[i].wy,
								  ts->report_info.fingers[i].z);
		}
	}
	if(isEvent){
		input_sync(ts->input);
		isEvent = 0;
	}

	for(i = 0;i < fingerMax;i++){
		if(ts->report_info.fingers[i].state != 0x00){
			isEvent = 1;
			synaptics_ts_report_touch_off(ts, i,
								  ts->report_info.fingers[i].x,
								  ts->report_info.fingers[i].y,
								  0,
								  0,
								  0,
								  0);
		}
	}
	if(isEvent){
		input_sync(ts->input);
		ts->touch_state.numOfFingers = 0;
		memset(&ts->report_info, 0, sizeof(ts->report_info));
	}
}

/* -----------------------------------------------------------------------------------
 */
static int synaptics_ts_tm_irqcheck(struct synaptics_ts_rmi_spi *ts)
{
	int rc;
	u8 sts;

	rc = synaptics_ts_fwctl_irqclear_get_irqfactor(ts, &sts);
	if((rc == 0) && ((sts & SYNAPTICS_TS_IRQ_ANALOG) != 0x00)){
		return 1;

	}else{
		return 0;

	}
}

static int synaptics_ts_tm_wait_attn(struct synaptics_ts_rmi_spi *ts)
{
	int rc;

	rc = wait_event_interruptible_timeout(ts->diag.tm_wait_ack,
			ts->diag.tm_ack == 1 || ts->diag.tm_stop == 1,
			msecs_to_jiffies(SYNAPTICS_TS_FWTESTMODE_ACK_TMO));

	if(ts->diag.tm_ack == 0 || ts->diag.tm_stop == 1){
		SYNAPTICS_TS_LOG_ERR_PRINT("synaptics_ts_tm_wait_attn() tm_ack:%d, tm_stop:%d\n", ts->diag.tm_ack, ts->diag.tm_stop);
		return -1;
	}

	ts->diag.tm_ack = 0;
	return 0;
}

static void synaptics_ts_tm_wakeup(struct synaptics_ts_rmi_spi *ts)
{
	ts->diag.tm_ack = 1;
	wake_up_interruptible(&ts->diag.tm_wait_ack);
}

static void synaptics_ts_tm_cancel(struct synaptics_ts_rmi_spi *ts)
{
	ts->diag.tm_stop = 1;

	wake_up_interruptible(&ts->diag.tm_wait_ack);
}

static int synaptics_ts_get_tm_rxsize(struct synaptics_ts_rmi_spi *ts)
{
	return synaptics_ts_fwctl_get_tm_rxsize(ts);
}

static int synaptics_ts_get_tm_txsize(struct synaptics_ts_rmi_spi *ts)
{
	return synaptics_ts_fwctl_get_tm_txsize(ts);
}

static int synaptics_ts_start_tm(struct synaptics_ts_rmi_spi *ts)
{
	int rc;

	ts->diag.tm_stop = 0;
	ts->diag.tm_ack = 0;

	rc = synaptics_ts_fwctl_start_testmode(ts, ts->diag.tm_mode);

	return rc;
}

static int synaptics_ts_baseline_offset_disable(struct synaptics_ts_rmi_spi *ts)
{
	return synaptics_ts_fwctl_baseline_offset_disable(ts);
}

static void synaptics_ts_stop_tm(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_tm_cancel(ts);
	synaptics_ts_fwctl_stop_testmode(ts);
	synaptics_ts_init_param(ts);
}

static void synaptics_ts_read_tmdata(struct synaptics_ts_rmi_spi *ts, u8 mode)
{
	int rc;

	if(mode == SYNAPTICS_TS_TMMODE_FRAMELINE){
		synaptics_ts_mutex_lock_ctrl();
		rc = synaptics_ts_fwctl_cmd_tm_frameline(ts, ts->diag.tm_mode);
		synaptics_ts_mutex_unlock_ctrl();
		if(rc == 0){
			if(synaptics_ts_tm_wait_attn(ts) != 0) goto tm_read_cancel;
		}
		synaptics_ts_mutex_lock_ctrl();
		rc = synaptics_ts_fwctl_get_tm_frameline(ts, ts->diag.tm_mode, ts->diag.tm_data);
		synaptics_ts_mutex_unlock_ctrl();

	}else if(mode == SYNAPTICS_TS_TMMODE_BASELINE){
		synaptics_ts_mutex_lock_ctrl();
		rc = synaptics_ts_fwctl_cmd_tm_baseline(ts, ts->diag.tm_mode);
		synaptics_ts_mutex_unlock_ctrl();
		if(rc == 0){
			if(synaptics_ts_tm_wait_attn(ts) != 0) goto tm_read_cancel;
		}
		synaptics_ts_mutex_lock_ctrl();
		rc = synaptics_ts_fwctl_get_tm_baseline(ts, ts->diag.tm_mode, ts->diag.tm_data);
		synaptics_ts_mutex_unlock_ctrl();

	}else if(mode == SYNAPTICS_TS_TMMODE_BASELINE_RAW){
		synaptics_ts_mutex_lock_ctrl();
		rc = synaptics_ts_fwctl_cmd_tm_baseline_raw(ts, ts->diag.tm_mode);
		synaptics_ts_mutex_unlock_ctrl();
		if(rc == 0){
			if(synaptics_ts_tm_wait_attn(ts) != 0) goto tm_read_cancel;
		}
		synaptics_ts_mutex_lock_ctrl();
		rc = synaptics_ts_fwctl_get_tm_baseline_raw(ts, ts->diag.tm_mode, ts->diag.tm_data);
		synaptics_ts_mutex_unlock_ctrl();

	}else if(mode == SYNAPTICS_TS_TMMODE_HYBRID_ADC){
		synaptics_ts_mutex_lock_ctrl();
		rc = synaptics_ts_fwctl_cmd_tm_hybrid_adc(ts, ts->diag.tm_mode);
		synaptics_ts_mutex_unlock_ctrl();
		if(rc == 0){
			if(synaptics_ts_tm_wait_attn(ts) != 0) goto tm_read_cancel;
		}
		synaptics_ts_mutex_lock_ctrl();
		rc = synaptics_ts_fwctl_get_tm_hybrid_adc(ts, ts->diag.tm_mode, ts->diag.tm_data);
		synaptics_ts_mutex_unlock_ctrl();

	}else if(mode == SYNAPTICS_TS_TMMODE_ADC_RANGE){
		synaptics_ts_mutex_lock_ctrl();
		rc = synaptics_ts_fwctl_cmd_tm_adc_range(ts, ts->diag.tm_mode);
		synaptics_ts_mutex_unlock_ctrl();
		if(rc == 0){
			if(synaptics_ts_tm_wait_attn(ts) != 0) goto tm_read_cancel;
		}
		synaptics_ts_mutex_lock_ctrl();
		rc = synaptics_ts_fwctl_get_tm_adc_range(ts, ts->diag.tm_mode, ts->diag.tm_data);
		synaptics_ts_mutex_unlock_ctrl();

	}else if(mode == SYNAPTICS_TS_TMMODE_MOISTURE){
		synaptics_ts_mutex_lock_ctrl();
		rc = synaptics_ts_fwctl_cmd_tm_moisture(ts, ts->diag.tm_mode);
		synaptics_ts_mutex_unlock_ctrl();
		if(rc == 0){
			if(synaptics_ts_tm_wait_attn(ts) != 0) goto tm_read_cancel;
		}
		synaptics_ts_mutex_lock_ctrl();
		rc = synaptics_ts_fwctl_get_tm_moisture(ts, ts->diag.tm_mode, ts->diag.tm_data);
		synaptics_ts_mutex_unlock_ctrl();

	}else if(mode == SYNAPTICS_TS_TMMODE_MOISTURE_NO_MASK){
		synaptics_ts_mutex_lock_ctrl();
		rc = synaptics_ts_fwctl_cmd_tm_moisture_no_mask(ts, ts->diag.tm_mode);
		synaptics_ts_mutex_unlock_ctrl();
		if(rc == 0){
			if(synaptics_ts_tm_wait_attn(ts) != 0) goto tm_read_cancel;
		}
		synaptics_ts_mutex_lock_ctrl();
		rc = synaptics_ts_fwctl_get_tm_moisture_no_mask(ts, ts->diag.tm_mode, ts->diag.tm_data);
		synaptics_ts_mutex_unlock_ctrl();

	}else{
		memset(ts->diag.tm_data, 0, sizeof(ts->diag.tm_data));
	}
	return;

tm_read_cancel:
	memset(ts->diag.tm_data, 0, sizeof(ts->diag.tm_data));
	return;
}

/* -----------------------------------------------------------------------------------
 */
static void synaptics_ts_irq_disable(struct synaptics_ts_rmi_spi *ts)
{
	if(ts->irq_mgr.state != SYNAPTICS_TS_IRQ_STATE_DISABLE){
		disable_irq_nosync(ts->irq_mgr.irq);
		ts->irq_mgr.state = SYNAPTICS_TS_IRQ_STATE_DISABLE;
	}

	if(ts->irq_mgr.wake != SYNAPTICS_TS_IRQ_WAKE_DISABLE){
		disable_irq_wake(ts->irq_mgr.irq);
		ts->irq_mgr.wake = SYNAPTICS_TS_IRQ_WAKE_DISABLE;
	}
}

static void synaptics_ts_irq_enable(struct synaptics_ts_rmi_spi *ts)	
{
	if(ts->irq_mgr.wake != SYNAPTICS_TS_IRQ_WAKE_ENABLE){
		enable_irq_wake(ts->irq_mgr.irq);
		ts->irq_mgr.wake = SYNAPTICS_TS_IRQ_WAKE_ENABLE;
	}

	if(ts->irq_mgr.state != SYNAPTICS_TS_IRQ_STATE_ENABLE){
		enable_irq(ts->irq_mgr.irq);
		ts->irq_mgr.state = SYNAPTICS_TS_IRQ_STATE_ENABLE;
	}
}

static int synaptics_ts_irq_resuest(struct synaptics_ts_rmi_spi *ts)
{
	int rc;

	rc = request_threaded_irq(ts->irq_mgr.irq,
						  synaptics_ts_irq_handler,
						  synaptics_ts_irq,
						  IRQF_TRIGGER_LOW | IRQF_ONESHOT,
						  SYNAPTICS_TS_DEVNAME,
						  ts);

	if(rc){
		SYNAPTICS_TS_LOG_ERR_PRINT("request_threaded_irq error:%d\n",rc);
		return -1;
	}

	ts->irq_mgr.state = SYNAPTICS_TS_IRQ_STATE_ENABLE;
	ts->irq_mgr.wake  = SYNAPTICS_TS_IRQ_WAKE_DISABLE;
	synaptics_ts_irq_disable(ts);
	return 0;
}

static void synaptics_ts_irqtimer_start(struct synaptics_ts_rmi_spi *ts, long time_ms)
{
	schedule_delayed_work(&ts->tmo_check, msecs_to_jiffies(time_ms));
}

static void synaptics_ts_irqtimer_stop(struct synaptics_ts_rmi_spi *ts)
{
	cancel_delayed_work(&ts->tmo_check);
}

static void synaptics_ts_read_touchevent(struct synaptics_ts_rmi_spi *ts, int state)
{
	u8 buf[2 + SYNAPTICS_TS_FINGER_MAX * 8];
	u8 event;
	u8 irq_sts, ext_sts;
	u8 *pFingerInfoBuf;
	struct synaptics_ts_touch_info info;

	memset(buf, 0, sizeof(buf));
	memset(&info, 0, sizeof(info));
	synaptics_ts_fwctl_get_fingerinfo(ts, buf, 0, &irq_sts, &ext_sts, &pFingerInfoBuf);

	if(ts->wakeup_touch_event_inhibit_state != 0){
		memset(pFingerInfoBuf, 0, sizeof(buf) - 2);
	}

	synaptics_ts_mutex_lock_wakeup_fail_touch_event_reject();
	if(ts->wakeup_fail_touch_event_reject_rezero_exec != 0){
		memset(pFingerInfoBuf, 0, sizeof(buf) - 2);
		ts->wakeup_fail_touch_event_reject_rezero_exec = 0;
	}
	synaptics_ts_mutex_unlock_wakeup_fail_touch_event_reject();

	switch(state){
	case SYNAPTICS_TS_STATE_SLEEP:
	case SYNAPTICS_TS_STATE_IDLE:
		break;

	case SYNAPTICS_TS_STATE_ACTIVE:
	default:
		synaptics_ts_calc_notify(ts, pFingerInfoBuf, &info, &event);

		if(event != 0xff){
			synaptics_ts_event_report(ts, &info, event);
		}

		memcpy(&ts->fw_report_info_store, &ts->fw_report_info, sizeof(ts->fw_report_info));

		break;
	}
}

static int synaptics_ts_loader_irqclr(struct synaptics_ts_rmi_spi *ts)
{
	int rc;
	u8 sts;
	rc =  synaptics_ts_fwctl_irqclear_get_irqfactor(ts, &sts);
	if(rc == 0){
		return sts;
	}else{
		return 0;
	}
}

/* -----------------------------------------------------------------------------------
 */
#if defined( SYNAPTICS_TS_BOOT_FWUPDATE_ENABLE )
static int synaptics_ts_boot_fwupdate_enable_check(struct synaptics_ts_rmi_spi *ts)	
{
	#if defined( SYNAPTICS_TS_TPIN_CHECK_ENABLE )
		if(synaptics_ts_tpin_enable_check(ts) != 0){
			return 0;
		}
	#endif /* SYNAPTICS_TS_TPIN_CHECK_ENABLE */

	return 1;
}
#endif /* #if defined( SYNAPTICS_TS_BOOT_FWUPDATE_ENABLE ) */

static int synaptics_ts_fwupdate_enable(struct synaptics_ts_rmi_spi *ts)
{
#if defined( SYNAPTICS_TS_FWUPDATE_DISABLE )
	return 0;
#else
	return 1;
#endif /* #if defined( SYNAPTICS_TS_FWUPDATE_DISABLE ) */
}

static int synaptics_ts_loader_wait_attn(struct synaptics_ts_rmi_spi *ts)
{
	int rc;

	rc = wait_event_interruptible_timeout(ts->loader.wait_ack,
			ts->loader.ack == 1,
			msecs_to_jiffies(SYNAPTICS_TS_BOOTLOADER_ACK_TMO));

	if(0 == rc && 0 == ts->loader.ack){
		SYNAPTICS_TS_LOG_ERR_PRINT("synaptics_ts_loader_wait_attn() ACK:%d\n", ts->loader.ack);
		return -1;
	}

	if(0 == rc){
		SYNAPTICS_TS_LOG_ERR_PRINT("synaptics_ts_loader_wait_attn() warning rc = %d\n", rc);
	}

	ts->loader.ack = 0;

	return 0;
}

static void synaptics_ts_loader_wakeup(struct synaptics_ts_rmi_spi *ts)
{
	ts->loader.ack = 1;
	wake_up_interruptible(&ts->loader.wait_ack);
}

static int synaptics_ts_enter_bootloader(struct synaptics_ts_rmi_spi *ts)
{
	int rc;

	synaptics_ts_mutex_lock_loader();

	request_event(ts, SYNAPTICS_TS_EVENT_STOP, 0);
	msleep(SYNAPTICS_TS_SLEEP_IN_WAIT_MS);
	if(request_event(ts, SYNAPTICS_TS_EVENT_STARTLOADER, 0) != 0){
		SYNAPTICS_TS_LOG_ERR_PRINT("synaptics_ts_enter_bootloader() start loader error\n");
		goto err_exit;
	}
	synaptics_ts_wait_startup(ts);

	synaptics_ts_sleep(ts, 1);

	ts->loader.ack = 0;
	synaptics_ts_fwctl_loader_cmd_enterbl(ts);
	rc = synaptics_ts_loader_wait_attn(ts);
	if(rc){
		SYNAPTICS_TS_LOG_ERR_PRINT("synaptics_ts_enter_bootloader() mode change error\n");
		goto err_exit;
	}

	synaptics_ts_fwctl_set_dev_state(ts, SYNAPTICS_TS_DEV_STATE_LOADER);

	if(synaptics_ts_map_construct(ts, 0) != 0){
		SYNAPTICS_TS_LOG_ERR_PRINT("synaptics_ts_map_construct() error!!\n");
	}

	synaptics_ts_mutex_unlock_loader();
	return 0;

err_exit:
	synaptics_ts_mutex_unlock_loader();
	return -1;
}

static int synaptics_ts_exit_bootloader(struct synaptics_ts_rmi_spi *ts)
{
	int rc;

	rc = synaptics_ts_fwctl_loader_exit(ts);
	request_event(ts, SYNAPTICS_TS_EVENT_STOP, 0);

	return rc;
}

static int synaptics_ts_lockdown_bootloader(struct synaptics_ts_rmi_spi *ts, u8* fwdata)
{
	return 0;
}

static int synaptics_ts_flash_erase(struct synaptics_ts_rmi_spi *ts)
{
	int rc;

	if(!synaptics_ts_fwupdate_enable(ts)){
		return 0;
	}
	synaptics_ts_mutex_lock_loader();

	rc = synaptics_ts_fwctl_loader_cmd_erase(ts);
	if(rc == 0)	rc = synaptics_ts_loader_wait_attn(ts);
	if(rc == 0)	rc = synaptics_ts_fwctl_loader_get_result_erase(ts);
	if(rc == 0)	rc = synaptics_ts_fwctl_loader_init_writeconfig(ts);

	synaptics_ts_mutex_unlock_loader();
	return rc;
}

static int synaptics_ts_flash_writeImage(struct synaptics_ts_rmi_spi *ts, u8 *fwdata)
{
	int rc;

	if(!synaptics_ts_fwupdate_enable(ts)){
		return 0;
	}

	synaptics_ts_mutex_lock_loader();

	rc = synaptics_ts_fwctl_loader_write_image(ts, fwdata, synaptics_ts_fwctl_loader_get_blocksize(ts));
	if(rc == 0)	rc = synaptics_ts_fwctl_loader_cmd_writeimage(ts);
	if(rc == 0)	rc = synaptics_ts_loader_wait_attn(ts);
	if(rc == 0)	rc = synaptics_ts_fwctl_loader_get_result_writeimage(ts);

	synaptics_ts_mutex_unlock_loader();

	return rc;
}

static int synaptics_ts_flash_writeConfig(struct synaptics_ts_rmi_spi *ts, u8 *fwdata)
{
	int rc;
	int block;
	int blockNum;
	int blockSize;

	if(!synaptics_ts_fwupdate_enable(ts)){
		return 0;
	}

	synaptics_ts_mutex_lock_loader();

	blockNum  = (int)synaptics_ts_fwctl_loader_get_config_blocknum(ts);
	blockSize = (int)synaptics_ts_fwctl_loader_get_blocksize(ts);
	rc = synaptics_ts_fwctl_loader_init_writeconfig(ts);
	for(block = 0;(rc == 0)&&(block < blockNum);block++){
		rc = synaptics_ts_fwctl_loader_write_config(ts, &fwdata[block * blockSize], blockSize);
		if(rc == 0)	rc = synaptics_ts_fwctl_loader_cmd_writeconfig(ts);
		if(rc == 0)	rc = synaptics_ts_loader_wait_attn(ts);
		if(rc == 0)	rc = synaptics_ts_fwctl_loader_get_result_writeconfig(ts);
	}
	if(rc == 0)	rc = synaptics_ts_exit_bootloader(ts);

	synaptics_ts_mutex_unlock_loader();
	return rc;
}

static int synaptics_ts_fw_update(struct synaptics_ts_rmi_spi *ts, const unsigned char *fw_data)
{
	int i;
	unsigned long blockSize;
	unsigned long blockNum;

	if(0 != synaptics_ts_enter_bootloader(ts)){
		SYNAPTICS_TS_LOG_ERR_PRINT("error - synaptics_ts_enter_bootloader()\n");
		return -1;
	}

	if(0 != synaptics_ts_lockdown_bootloader(ts, (u8*)&fw_data[0x00d0])){
		SYNAPTICS_TS_LOG_ERR_PRINT("error - synaptics_ts_lockdown_bootloader()\n");
		return -1;
	}

	if(0 != synaptics_ts_flash_erase(ts)){
		SYNAPTICS_TS_LOG_ERR_PRINT("error - synaptics_ts_flash_erase()\n");
		return -1;
	}

	blockSize = synaptics_ts_fwctl_loader_get_blocksize(ts);
	blockNum  = synaptics_ts_fwctl_loader_get_firm_blocknum(ts);

	for(i = 0;i < blockNum;i++){
		if(0 != synaptics_ts_flash_writeImage(ts, (u8*)&fw_data[0x0100 + i * blockSize])){
			SYNAPTICS_TS_LOG_ERR_PRINT("error - synaptics_ts_flash_writeImage(%d)\n", i);
			return -1;
		}
	}

	if(0 != synaptics_ts_flash_writeConfig(ts, (u8*)&fw_data[0x0100 + (blockNum * blockSize)])){
		SYNAPTICS_TS_LOG_ERR_PRINT("error - synaptics_ts_flash_writeConfig()\n");
		return -1;
	}
	if(0 != synaptics_ts_exit_bootloader(ts)){
		SYNAPTICS_TS_LOG_ERR_PRINT("error - synaptics_ts_exit_bootloader()\n");
		return -1;
	}
	DBG_PRINTK("fw update done\n");

	return 0;
}

/* -----------------------------------------------------------------------------------
 */
static int request_event(struct synaptics_ts_rmi_spi *ts, int event, int param)	
{
	int ret;

	synaptics_ts_mutex_lock_ctrl();

	switch(event){
	case SYNAPTICS_TS_EVENT_START:
		ret = state_func_tbl[ts->state_mgr.state]->start(ts, param);
		break;
	case SYNAPTICS_TS_EVENT_STOP:
		ret = state_func_tbl[ts->state_mgr.state]->stop(ts, param);
		break;
	case SYNAPTICS_TS_EVENT_SLEEP:
		ret = state_func_tbl[ts->state_mgr.state]->sleep(ts, param);
		break;
	case SYNAPTICS_TS_EVENT_WAKEUP:
		ret = state_func_tbl[ts->state_mgr.state]->wakeup(ts, param);
		break;
	case SYNAPTICS_TS_EVENT_STARTLOADER:
		ret = state_func_tbl[ts->state_mgr.state]->start_ldr(ts, param);
		break;
	case SYNAPTICS_TS_EVENT_STARTTM:
		ret = state_func_tbl[ts->state_mgr.state]->start_tm(ts, param);
		break;
	case SYNAPTICS_TS_EVENT_STOPTM:
		ret = state_func_tbl[ts->state_mgr.state]->stop_tm(ts, param);
		break;
	case SYNAPTICS_TS_EVENT_INTERRUPT:
		ret = state_func_tbl[ts->state_mgr.state]->interrupt(ts, param);
		break;
	case SYNAPTICS_TS_EVENT_TIMEOUT:
		ret = state_func_tbl[ts->state_mgr.state]->timeout(ts, param);
		break;
	default:
		ret = -1;
		break;
	}

	synaptics_ts_mutex_unlock_ctrl();

	return ret;
}

static int state_change(struct synaptics_ts_rmi_spi *ts, int state)
{
	int ret = 0;
	int old_state = ts->state_mgr.state;

	if(ts->state_mgr.state != state){
		ts->state_mgr.state = state;
		ret = state_func_tbl[ts->state_mgr.state]->enter(ts, old_state);
	}
	return ret;
}

/* -----------------------------------------------------------------------------------
 */
static int synaptics_ts_statef_nop(struct synaptics_ts_rmi_spi *ts, int param)
{
	return 0;
}

static int synaptics_ts_statef_cmn_error(struct synaptics_ts_rmi_spi *ts, int param)
{
	return -1;
}

static int synaptics_ts_statef_cmn_stop(struct synaptics_ts_rmi_spi *ts, int param)
{
	synaptics_ts_standby_param(ts);
	synaptics_ts_irq_disable(ts);
	synaptics_ts_system_set_sleep(ts);
	state_change(ts, SYNAPTICS_TS_STATE_IDLE);
	return 0;
}

/* -----------------------------------------------------------------------------------
 */
static int synaptics_ts_statef_idle_start(struct synaptics_ts_rmi_spi *ts, int param)
{
	#if defined( SYNAPTICS_TS_TPIN_CHECK_ENABLE )
		if(synaptics_ts_tpin_enable_check(ts) != 0){
			return -1;
		}
	#endif /* SYNAPTICS_TS_TPIN_CHECK_ENABLE */

	synaptics_ts_system_set_wakeup(ts);
	synaptics_ts_clr_startup_err(ts);
	synaptics_ts_reset(ts);
	synaptics_ts_irq_enable(ts);
	synaptics_ts_irqtimer_start(ts, 100);
	synaptics_ts_set_startmode(ts, SYNAPTICS_TS_MODE_NORMAL);
	state_change(ts, SYNAPTICS_TS_STATE_WAIT_WAKEUP);
	return 0;
}

static int synaptics_ts_statef_idle_start_ldr(struct synaptics_ts_rmi_spi *ts, int param)
{
	#if defined( SYNAPTICS_TS_TPIN_CHECK_ENABLE )
		if(synaptics_ts_tpin_enable_check(ts) != 0){
			return -1;
		}
	#endif /* SYNAPTICS_TS_TPIN_CHECK_ENABLE */

	synaptics_ts_system_set_wakeup(ts);
	synaptics_ts_clr_startup_err(ts);
	synaptics_ts_reset(ts);
	synaptics_ts_irq_enable(ts);
	synaptics_ts_irqtimer_start(ts, 100);
	synaptics_ts_set_startmode(ts, SYNAPTICS_TS_MODE_LOADER);
	state_change(ts, SYNAPTICS_TS_STATE_WAIT_WAKEUP);
	return 0;
}

static int synaptics_ts_statef_idle_int(struct synaptics_ts_rmi_spi *ts, int param)
{
	synaptics_ts_read_touchevent(ts, SYNAPTICS_TS_STATE_IDLE);
	return 0;
}

/* -----------------------------------------------------------------------------------
 */
static int synaptics_ts_statef_waiwakeup_stop(struct synaptics_ts_rmi_spi *ts, int param)
{
	synaptics_ts_irqtimer_stop(ts);
	synaptics_ts_statef_cmn_stop(ts, param);
	return 0;
}

static int synaptics_ts_statef_waiwakeup_int(struct synaptics_ts_rmi_spi *ts, int param)
{
	synaptics_ts_reset_startuptime(ts);
	synaptics_ts_irqtimer_stop(ts);
	synaptics_ts_irqtimer_start(ts, 1000);
	state_change(ts, SYNAPTICS_TS_STATE_WAIT_READY);
	return 0;
}

static int synaptics_ts_statef_waiwakeup_tmo(struct synaptics_ts_rmi_spi *ts, int param)
{
	synaptics_ts_irqtimer_start(ts, 1000);
	state_change(ts, SYNAPTICS_TS_STATE_WAIT_READY);
	return 0;
}

/* -----------------------------------------------------------------------------------
 */
static int synaptics_ts_state_waiready_stop(struct synaptics_ts_rmi_spi *ts, int param)
{
	synaptics_ts_irqtimer_stop(ts);
	synaptics_ts_statef_cmn_stop(ts, param);
	return 0;
}

static int synaptics_ts_state_waiready_int(struct synaptics_ts_rmi_spi *ts, int param)
{
	int rc;
	int retry = SYNAPTICS_TS_PDT_READ_RETRY_COUNT;
	unsigned long time;
	if((time = synaptics_ts_check_startuptime(ts)) != 0){
		msleep(time);
	}

	synaptics_ts_irqtimer_stop(ts);

	do{
		rc = synaptics_ts_map_construct(ts, 1);
		if(rc){
			msleep(SYNAPTICS_TS_PDT_READ_RETRY_INTERVAL);
		}
	}while(rc != 0 && retry-- > 0);

	if(SYNAPTICS_TS_MODE_NORMAL == synaptics_ts_get_startmode(ts)){
		state_change(ts, SYNAPTICS_TS_STATE_ACTIVE);
	}else{
		state_change(ts, SYNAPTICS_TS_STATE_BOOTLOADER);
	}

	if(rc != 0){
		synaptics_ts_notify_startup(ts, SYNAPTICS_TS_STARTUP_FAILED);
	}else{
		synaptics_ts_notify_startup(ts, SYNAPTICS_TS_STARTUP_SUCCESS);
	}
	return 0;
}

static int synaptics_ts_state_waiready_tmo(struct synaptics_ts_rmi_spi *ts, int param)
{
	int rc;
	int retry = SYNAPTICS_TS_PDT_READ_RETRY_COUNT;

	do{
		rc = synaptics_ts_map_construct(ts, 1);
		if(rc){
			msleep(SYNAPTICS_TS_PDT_READ_RETRY_INTERVAL);
		}
	}while(rc != 0 && retry-- > 0);

	if(SYNAPTICS_TS_MODE_NORMAL == synaptics_ts_get_startmode(ts)){
		state_change(ts, SYNAPTICS_TS_STATE_ACTIVE);
	}else{
		state_change(ts, SYNAPTICS_TS_STATE_BOOTLOADER);
	}

	if(rc != 0){
		synaptics_ts_notify_startup(ts, SYNAPTICS_TS_STARTUP_FAILED);
	}else{
		synaptics_ts_notify_startup(ts, SYNAPTICS_TS_STARTUP_SUCCESS);
	}
	return 0;
}

/* -----------------------------------------------------------------------------------
 */
static int synaptics_ts_statef_active_enter(struct synaptics_ts_rmi_spi *ts, int param)
{
	if(param == SYNAPTICS_TS_STATE_WAIT_READY){
		synaptics_ts_init_param(ts);
		if(ts->poll_info.boot_rezero_flag == 0){
			ts->poll_info.boot_rezero_flag = 1;
		}
		synaptics_ts_read_touchevent(ts, ts->state_mgr.state);
		synaptics_ts_irq_enable(ts);
	}

	return 0;
}

static int synaptics_ts_statef_active_stop(struct synaptics_ts_rmi_spi *ts, int param)
{
	synaptics_ts_irq_disable(ts);
	return synaptics_ts_statef_cmn_stop(ts, param);
}

static int synaptics_ts_statef_active_sleep(struct synaptics_ts_rmi_spi *ts, int param)
{
	state_change(ts, SYNAPTICS_TS_STATE_SLEEP);
	return 0;
}

static int synaptics_ts_statef_active_starttm(struct synaptics_ts_rmi_spi *ts, int param)
{
	state_change(ts, SYNAPTICS_TS_STATE_FWTESTMODE);
	return 0;
}

static int synaptics_ts_statef_active_int(struct synaptics_ts_rmi_spi *ts, int param)
{
	synaptics_ts_read_touchevent(ts, SYNAPTICS_TS_STATE_ACTIVE);
	return 0;
}

/* -----------------------------------------------------------------------------------
 */
static int synaptics_ts_statef_loader_enter(struct synaptics_ts_rmi_spi *ts, int param)
{
	synaptics_ts_wake_lock_for_fwupdate(ts);
	synaptics_ts_irq_enable(ts);

	synaptics_ts_loader_irqclr(ts);
	return 0;
}

static int synaptics_ts_statef_loader_stop(struct synaptics_ts_rmi_spi *ts, int param)
{
	synaptics_ts_irq_disable(ts);

	synaptics_ts_wake_unlock_for_fwupdate(ts);

	return synaptics_ts_statef_cmn_stop(ts, param);
}

static int synaptics_ts_statef_loader_int(struct synaptics_ts_rmi_spi *ts, int param)
{
	if(synaptics_ts_loader_irqclr(ts) != 0){
		synaptics_ts_loader_wakeup(ts);
	}

	return 0;
}

/* -----------------------------------------------------------------------------------
 */
static int synaptics_ts_statef_fwtm_enter(struct synaptics_ts_rmi_spi *ts, int param)
{
	synaptics_ts_tm_irqcheck(ts);

	synaptics_ts_irq_enable(ts);

	synaptics_ts_start_tm(ts);
	return 0;
}

static int synaptics_ts_statef_fwtm_stop(struct synaptics_ts_rmi_spi *ts, int param)
{
	synaptics_ts_irq_disable(ts);

	return synaptics_ts_statef_cmn_stop(ts, param);
}

static int synaptics_ts_statef_fwtm_stoptm(struct synaptics_ts_rmi_spi *ts, int param)
{
	synaptics_ts_stop_tm(ts);
	state_change(ts, SYNAPTICS_TS_STATE_ACTIVE);
	return 0;
}

static int synaptics_ts_statef_fwtm_int(struct synaptics_ts_rmi_spi *ts, int param)
{
	if(synaptics_ts_tm_irqcheck(ts)){
		synaptics_ts_tm_wakeup(ts);
	}
	return 0;
}

/* -----------------------------------------------------------------------------------
 */
static int synaptics_ts_statef_sleep_enter(struct synaptics_ts_rmi_spi *ts, int param)
{
	synaptics_ts_event_force_touchup(ts);

	synaptics_ts_irq_disable(ts);

	{
		u8 buf;
		synaptics_ts_fwctl_irqclear_get_irqfactor(ts, &buf);
	}

	synaptics_ts_sleep(ts, 1);
	synaptics_ts_system_set_sleep(ts);

	return 0;
}

static int synaptics_ts_statef_sleep_wakeup(struct synaptics_ts_rmi_spi *ts, int param)
{
	synaptics_ts_irq_enable(ts);

	synaptics_ts_system_set_wakeup(ts);

	synaptics_ts_sleep(ts, 0);

	{
		u8 buf;
		synaptics_ts_fwctl_irqclear_get_irqfactor(ts, &buf);
	}

	synaptics_ts_rezero_request(ts,
						 SYNAPTICS_TS_REZERO_REQUEST_WAKEUP_REZERO,
						 SYNAPTICS_TS_REZERO_TRIGGER_WAKEUP);
	state_change(ts, SYNAPTICS_TS_STATE_ACTIVE);
	return 0;
}

static int synaptics_ts_statef_sleep_starttm(struct synaptics_ts_rmi_spi *ts, int param)
{
	synaptics_ts_system_set_wakeup(ts);
	synaptics_ts_sleep(ts, 0);
	state_change(ts, SYNAPTICS_TS_STATE_FWTESTMODE);
	return 0;
}

static int synaptics_ts_statef_sleep_int(struct synaptics_ts_rmi_spi *ts, int param)
{
	synaptics_ts_read_touchevent(ts, SYNAPTICS_TS_STATE_SLEEP);

	return 0;
}

/* -----------------------------------------------------------------------------------
 */
static int synaptics_ts_rmi_open(struct input_dev *dev)
{
	struct synaptics_ts_rmi_spi *ts = (struct synaptics_ts_rmi_spi*)input_get_drvdata(dev);

	synaptics_ts_func_request_async(ts, SYNAPTICS_TS_FUNC_REQ_EVENT_OPEN);

	return 0;
}

static void synaptics_ts_rmi_close(struct input_dev *dev)
{
	struct synaptics_ts_rmi_spi *ts = (struct synaptics_ts_rmi_spi*)input_get_drvdata(dev);

	synaptics_ts_func_request_async(ts, SYNAPTICS_TS_FUNC_REQ_EVENT_CLOSE);
}

static int synaptics_ts_init_internal_variables(struct synaptics_ts_rmi_spi *ts)
{
	int result = 0;
	
	INIT_DELAYED_WORK(&ts->tmo_check, synaptics_ts_work_tmof);

	init_waitqueue_head(&ts->wait_start);
	init_waitqueue_head(&ts->loader.wait_ack);
	init_waitqueue_head(&ts->diag.wait);
	init_waitqueue_head(&ts->diag.tm_wait_ack);

	hrtimer_init(&ts->rezero_delayed_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	ts->rezero_delayed_timer.function = synaptics_ts_delayed_rezero_timer_function;
	INIT_WORK(&ts->rezero_delayed_work, synaptics_ts_rezero_delayed_work_function);

	result = synaptics_ts_func_async_init(ts);
	if(result < 0){
		goto fail_init;
	}

	synaptics_ts_set_startup_min_time(ts, SYNAPTICS_TS_STARTUP_MIN_TIME);

	ts->state_mgr.state = SYNAPTICS_TS_STATE_IDLE;
	ts->loader.ack = 0;
	ts->diag.event = 0;

	memset(&ts->poll_info,   0, sizeof(ts->poll_info));
	memset(&ts->fw_report_info, 0, sizeof(ts->fw_report_info));
	memset(&ts->fw_report_info_store, 0, sizeof(ts->fw_report_info_store));
	memset(&ts->report_info, 0, sizeof(ts->report_info));
	memset(&ts->touch_state, 0, sizeof(ts->touch_state));

	synaptics_ts_cpu_idle_sleep_wake_lock_init(ts);
	synaptics_ts_fwupdate_wake_lock_init(ts);

	synaptics_ts_fwctl_set_dev_state(ts, SYNAPTICS_TS_DEV_STATE_SLEEP);

	ts->deter_suspend_spi.wake_lock_state = 0;
	memset(&ts->deter_suspend_spi, 0, sizeof(ts->deter_suspend_spi));
	wake_lock_init(&ts->deter_suspend_spi.wake_lock, WAKE_LOCK_SUSPEND, "synaptics_ts_resume_wake_lock");
	ts->deter_suspend_spi.pm_qos_lock_idle.type = PM_QOS_REQ_ALL_CORES;
	pm_qos_add_request(&ts->deter_suspend_spi.pm_qos_lock_idle, PM_QOS_CPU_DMA_LATENCY, PM_QOS_DEFAULT_VALUE);
	INIT_WORK(&ts->deter_suspend_spi.pending_proc_work, synaptics_ts_deter_suspend_spi_pending_proc_work_function);

	ts->wakeup_touch_event_inhibit_state = 0;

	/* -------------------------------------------------------------------------- */
	return 0;

fail_init:
	synaptics_ts_func_async_deinit(ts);

	return result;
}


static void synaptics_ts_deinit_internal_variables(struct synaptics_ts_rmi_spi *ts)
{
	if(ts){
		hrtimer_cancel(&ts->rezero_delayed_timer);

		synaptics_ts_func_async_deinit(ts);
		synaptics_ts_cpu_idle_sleep_wake_lock_deinit(ts);
		synaptics_ts_fwupdate_wake_lock_deinit(ts);
	}
}

static int synaptics_ts_init_inputdev(struct synaptics_ts_rmi_spi *ts, struct device *ctrl_dev_p, char *modalias)
{
	ts->input = input_allocate_device();
	if (!ts->input){
		SYNAPTICS_TS_LOG_ERR_PRINT("Failed input_allocate_device\n");
		return -ENOMEM;
	}

	ts->input->name 		= modalias;
	ts->input->phys			= ts->phys;
	ts->input->id.vendor	= 0x0001;
	ts->input->id.product	= 0x0002;
	ts->input->id.version	= 0x0100;
	ts->input->dev.parent	= ctrl_dev_p;
	ts->input->open			= synaptics_ts_rmi_open;
	ts->input->close		= synaptics_ts_rmi_close;

	/** set properties */
	__set_bit(EV_ABS, ts->input->evbit);
	__set_bit(INPUT_PROP_DIRECT, ts->input->propbit);

	input_set_drvdata(ts->input, ts);
	input_mt_init_slots(ts->input, SYNAPTICS_TS_FINGER_MAX, 0);

	if(ts->input->mt == NULL){
		input_free_device(ts->input);
		return -ENOMEM;
	}

	/** set parameters */
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, SYNAPTICS_TS_VAL_FINGER_WIDTH_MAXSIZE, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MINOR, 0, SYNAPTICS_TS_VAL_FINGER_WIDTH_MAXSIZE, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_ORIENTATION, 0, 1, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_X,  0, CONFIG_SYNAPTICS_TS_SY3000_LCD_SIZE_X - 1, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y,  0, CONFIG_SYNAPTICS_TS_SY3000_LCD_SIZE_Y - 1, 0, 0);

	input_set_abs_params(ts->input, ABS_MT_PRESSURE,    0, 255, 0, 0);

	/** register input device */
	if(input_register_device(ts->input) != 0){
		input_free_device(ts->input);
		return -EFAULT;
	}

	return 0;
}

static void synaptics_ts_deinit_inputdev(struct synaptics_ts_rmi_spi *ts)
{
	if(ts && ts->input){
		if(ts->input->mt){
			input_mt_destroy_slots(ts->input);
		}
		input_free_device(ts->input);
	}
}

#ifdef CONFIG_FB
static int synaptics_ts_fb_notifier_callback(struct notifier_block *self, unsigned long event, void *data)
{
	struct fb_event *evdata = data;
	int blank;
	struct synaptics_ts_rmi_spi *ts = gSynaptics_ts;

	if(ts == NULL){
		return 0;
	}

	if (evdata && evdata->info && evdata->data) {
		if(evdata->info->node == 0){
			if ((event == FB_EVENT_BLANK) || (event == FB_EARLY_EVENT_BLANK)) {
				blank = *(int *)evdata->data;

				if((event == FB_EARLY_EVENT_BLANK) && (blank == FB_BLANK_POWERDOWN)){
					if(synaptics_ts_check_suspend_state(ts, SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_SETSLEEP, 1) == 0){
						synaptics_ts_setsleep_proc(ts, 1);
					}
				}
				else if((event == FB_EVENT_BLANK) && (blank == FB_BLANK_UNBLANK)){
					if(synaptics_ts_check_suspend_state(ts, SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_SETSLEEP, 0) == 0){
						synaptics_ts_setsleep_proc(ts, 0);
					}
				}
				else if((event == FB_EVENT_BLANK) && (blank == FB_BLANK_NORMAL)){
					if(synaptics_ts_check_suspend_state(ts, SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_SETSLEEP, 0) == 0){
						synaptics_ts_setsleep_proc(ts, 0);
					}
				}
			}
		}
	}
	return 0;
}
#endif

static int synaptics_ts_rmi_core_probe(
						struct device *ctrl_dev_p,
						struct synaptics_ts_ctrl_functbl *func_p,
						void *ctrl_p,
						char *modalias,
						int gpio_irq)
{
	int result = 0;
	struct synaptics_ts_rmi_spi *ts;
	#ifdef CONFIG_OF
		; // nothing
	#else
		struct synaptics_ts_platform_data *pdata = ctrl_dev_p->platform_data;
	#endif /* CONFIG_OF */

	synaptics_ts_mutex_lock_ctrl();

	ts = kzalloc(sizeof(struct synaptics_ts_rmi_spi), GFP_KERNEL);
	if(!ts){
		SYNAPTICS_TS_LOG_ERR_PRINT("memory allocation error\n");
		result = -ENOMEM;
		synaptics_ts_mutex_unlock_ctrl();
		goto fail_alloc_mem;
	}

	result = synaptics_ts_fwctl_init(ts, ctrl_p, func_p);
	if(result){
		SYNAPTICS_TS_LOG_ERR_PRINT("no ctrl tpsdevice:error\n");
		result = -EFAULT;
		synaptics_ts_mutex_unlock_ctrl();
		goto fail_alloc_mem;
	}

	if(synaptics_ts_init_internal_variables(ts)){
		synaptics_ts_mutex_unlock_ctrl();
		goto fail_init_internal_variables;
	}

	/** set device info */
	dev_set_drvdata(ctrl_dev_p, ts);
	gSynaptics_ts = ts;
	ts->ctrl_dev_p = ctrl_dev_p;


	#ifdef CONFIG_OF
		ts->irq_mgr.irq	= irq_of_parse_and_map(ctrl_dev_p->of_node, 0);
		ts->rst_pin		= of_get_named_gpio(ctrl_dev_p->of_node, "synaptics_ts,rst_pin", 0);
		ts->tpin		= of_get_named_gpio(ctrl_dev_p->of_node, "synaptics_ts,test_mode_gpio", 0);
		if(!gpio_is_valid(ts->tpin)){
			ts->tpin = 0;
		}
		else{
			ts->pinctrl = devm_pinctrl_get(ctrl_dev_p);
			if(IS_ERR_OR_NULL(ts->pinctrl)){
				ts->tpin = 0;
			}
			else{
				ts->tpin_state_active = pinctrl_lookup_state(ts->pinctrl, "test_mode_pull_up");
				if(IS_ERR_OR_NULL(ts->tpin_state_active)){
					ts->tpin = 0;
				}

				ts->tpin_state_suspend = pinctrl_lookup_state(ts->pinctrl, "test_mode_pull_down");
				if(IS_ERR_OR_NULL(ts->tpin_state_active)){
					ts->tpin = 0;
				}
			}
		}
	#else
		ts->rst_pin		= pdata->gpio_rst;
		ts->irq_mgr.irq	= gpio_irq;
		ts->vddh_port_name	= NULL;
	#endif /* CONFIG_OF */

    if(!gpio_is_valid(ts->rst_pin)){
		SYNAPTICS_TS_LOG_ERR_PRINT("gpio resource error\n");
		result = -EFAULT;
		synaptics_ts_mutex_unlock_ctrl();
		goto fail_get_dtsinfo;
	}

	snprintf(ts->phys, sizeof(ts->phys), "%s", dev_name(ctrl_dev_p));

	/** setup device */
	#ifdef CONFIG_OF
		result = synaptics_ts_device_setup(ts->irq_mgr.irq, ts->rst_pin);
		if(result){
			SYNAPTICS_TS_LOG_ERR_PRINT("Filed synaptics_ts_device_setup\n");
			synaptics_ts_mutex_unlock_ctrl();
			goto fail_device_setup;
		}
	#else
		if (pdata && pdata->setup) {
			result = pdata->setup(ctrl_dev_p);
			if (result){
				synaptics_ts_mutex_unlock_ctrl();
				goto fail_alloc_mem;
			}
		}
	#endif /* CONFIG_OF */
	
	if(synaptics_ts_irq_resuest(ts)){
		result = -EFAULT;
		SYNAPTICS_TS_LOG_ERR_PRINT("request_irq error\n");
		synaptics_ts_mutex_unlock_ctrl();
		goto fail_irq_request;
	}

	synaptics_ts_mutex_unlock_ctrl();


	/** init device info */
	result = synaptics_ts_init_inputdev(ts, ctrl_dev_p, modalias);
	if(result != 0){
		goto fail_init_inputdev;
	}

	#ifdef CONFIG_OF
	{
		struct synaptics_ts_esd_regulator_info esd_regulator_info;

		esd_regulator_info.dev				= ctrl_dev_p;
		esd_regulator_info.rst_pin			= ts->rst_pin;
		esd_regulator_info.tp_pwr_en		= of_get_named_gpio(ctrl_dev_p->of_node, "synaptics_ts,tp_pwr_en", 0);
		esd_regulator_info.tp_spi_mosi		= of_get_named_gpio(ctrl_dev_p->of_node, "synaptics_ts,tp_spi_mosi", 0);
		esd_regulator_info.tp_spi_miso		= of_get_named_gpio(ctrl_dev_p->of_node, "synaptics_ts,tp_spi_miso", 0);
		esd_regulator_info.tp_spi_cs_n		= of_get_named_gpio(ctrl_dev_p->of_node, "synaptics_ts,tp_spi_cs_n", 0);
		esd_regulator_info.tp_spi_clk		= of_get_named_gpio(ctrl_dev_p->of_node, "synaptics_ts,tp_spi_clk", 0);
		esd_regulator_info.pinctrl			= ts->pinctrl;
		esd_regulator_info.esd_spi			= pinctrl_lookup_state(ts->pinctrl, "esd_spi");
		esd_regulator_info.esd_gpio			= pinctrl_lookup_state(ts->pinctrl, "esd_gpio");

		synaptics_ts_esd_regulator_init(&esd_regulator_info);
	}
	#endif /* CONFIG_OF */

	#ifdef CONFIG_FB
		ts->fb_notif.notifier_call = synaptics_ts_fb_notifier_callback;
		fb_register_client(&ts->fb_notif);
	#endif

	result = synaptics_ts_if_init();
	if(result != 0){
		SYNAPTICS_TS_LOG_ERR_PRINT("Failed init synaptics_ts_if\n");
		goto fail_init_synaptics_ts_if;
	}

	return 0;

fail_init_synaptics_ts_if:
fail_init_inputdev:
fail_irq_request:
fail_get_dtsinfo:
	synaptics_ts_deinit_internal_variables(ts);

fail_init_internal_variables:
fail_device_setup:
	kfree(ts);
	
fail_alloc_mem:
	return result;
}

static int synaptics_ts_rmi_core_remove(struct synaptics_ts_rmi_spi *ts, struct device *ctrl_dev_p)
{
	#ifndef CONFIG_OF
		struct synaptics_ts_platform_data *pdata = (struct synaptics_ts_platform_data *)&ctrl_dev_p->platform_data;
	#endif /* !CONFIG_OF */

	synaptics_ts_if_exit();

	gSynaptics_ts = NULL;

	if(ts){
		free_irq(ts->irq_mgr.irq, ts);

		#ifdef CONFIG_OF
			synaptics_ts_device_teardown(ts->irq_mgr.irq, ts->rst_pin);
		#else
			if (pdata && pdata->teardown){
				pdata->teardown(&ctrl_dev_p);
			}
		#endif /* CONFIG_OF */

		synaptics_ts_deinit_internal_variables(ts);

		synaptics_ts_deinit_inputdev(ts);

		synaptics_ts_fwctl_deinit(ts);

		synaptics_ts_esd_regulator_get();
		synaptics_ts_esd_regulator_remove();

		kfree(ts);
	}

	return 0;
}

static int synaptics_ts_rmi_core_suspend(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_set_suspend_state(ts);

	return 0;
}

static int synaptics_ts_rmi_core_resume(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_clr_suspend_state(ts);

	return 0;
}


/* ===========================================================================*/
/* ===========================================================================*/
/* ===========================================================================*/
/* -----------------------------------------------------------------------------------
 */
static DEFINE_MUTEX(synaptics_ts_cpu_idle_sleep_ctrl_lock);
static DEFINE_MUTEX(synaptics_ts_cpu_sleep_ctrl_for_fwupdate_lock);

/* -----------------------------------------------------------------------------------
 */
static void synaptics_ts_mutex_lock_cpu_idle_sleep_ctrl(void);
static void synaptics_ts_mutex_unlock_cpu_idle_sleep_ctrl(void);
static void synaptics_ts_wake_lock_idle_l(struct synaptics_ts_rmi_spi *ts);
static void synaptics_ts_wake_unlock_idle_l(struct synaptics_ts_rmi_spi *ts);

static void synaptics_ts_mutex_lock_cpu_sleep_ctrl(void);
static void synaptics_ts_mutex_unlock_cpu_sleep_ctrl(void);

static void synaptics_ts_func_open(struct synaptics_ts_rmi_spi *ts);
static void synaptics_ts_func_close(struct synaptics_ts_rmi_spi *ts);
static int synaptics_ts_func_enable(struct synaptics_ts_rmi_spi *ts);
static void synaptics_ts_func_disable(struct synaptics_ts_rmi_spi *ts);

static void synaptics_ts_func_request_async_complete(void *arg_p);
static void synaptics_ts_func_request_sync_complete(void *arg_p);
static void synaptics_ts_func_workq( struct work_struct *work_p );

/* -------------------------------------------------------------------------- */
struct synaptics_ts_req_msg {	//**********	SYNAPTICS_TS_ASYNC_OPEN_ENABLE
	struct list_head queue;
	void	(*complete)(void *context);
	void	*context;
	int		status;
	int		event;
	void	*param_p;
};

/* -----------------------------------------------------------------------------------
 */
static void synaptics_ts_mutex_lock_cpu_idle_sleep_ctrl(void)
{
	mutex_lock(&synaptics_ts_cpu_idle_sleep_ctrl_lock);
}

static void synaptics_ts_mutex_unlock_cpu_idle_sleep_ctrl(void)
{
	mutex_unlock(&synaptics_ts_cpu_idle_sleep_ctrl_lock);
}

static void synaptics_ts_wake_lock_idle_l(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_mutex_lock_cpu_idle_sleep_ctrl();
	if(ts->cpu_idle_sleep_ctrl_p->wake_lock_idle_state == 0){
		pm_qos_update_request(&ts->cpu_idle_sleep_ctrl_p->qos_cpu_latency, SYNAPTICS_TS_QOS_LATENCY_DEF_VALUE);
		ts->cpu_idle_sleep_ctrl_p->wake_lock_idle_state = 1;
	}
	synaptics_ts_mutex_unlock_cpu_idle_sleep_ctrl();
}

static void synaptics_ts_wake_unlock_idle_l(struct synaptics_ts_rmi_spi *ts)
{

	synaptics_ts_mutex_lock_cpu_idle_sleep_ctrl();
	if(ts->cpu_idle_sleep_ctrl_p->wake_lock_idle_state != 0){
		pm_qos_update_request(&ts->cpu_idle_sleep_ctrl_p->qos_cpu_latency, PM_QOS_DEFAULT_VALUE);
		ts->cpu_idle_sleep_ctrl_p->wake_lock_idle_state = 0;
	}
	synaptics_ts_mutex_unlock_cpu_idle_sleep_ctrl();
}

static void synaptics_ts_wake_lock_idle(struct synaptics_ts_rmi_spi *ts)
{
	if(SYNAPTICS_TS_STATE_ACTIVE == ts->state_mgr.state){
		synaptics_ts_wake_lock_idle_l(ts);
	}
}

static void synaptics_ts_wake_unlock_idle(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_wake_unlock_idle_l(ts);
}

static void synaptics_ts_cpu_idle_sleep_wake_lock_init( struct synaptics_ts_rmi_spi *ts )
{
	ts->cpu_idle_sleep_ctrl_p = kzalloc(sizeof(struct synaptics_ts_cpu_idle_sleep_ctrl_info), GFP_KERNEL);
	if(ts->cpu_idle_sleep_ctrl_p == NULL){
		SYNAPTICS_TS_LOG_ERR_PRINT("memory allocation error:%s()\n", __func__);
		return;
	}
	ts->cpu_idle_sleep_ctrl_p->qos_cpu_latency.type = PM_QOS_REQ_ALL_CORES;
	pm_qos_add_request(&ts->cpu_idle_sleep_ctrl_p->qos_cpu_latency, PM_QOS_CPU_DMA_LATENCY, PM_QOS_DEFAULT_VALUE);
}

static void synaptics_ts_cpu_idle_sleep_wake_lock_deinit( struct synaptics_ts_rmi_spi *ts )
{
	pm_qos_remove_request(&ts->cpu_idle_sleep_ctrl_p->qos_cpu_latency);

	if(ts->cpu_idle_sleep_ctrl_p)	kfree(ts->cpu_idle_sleep_ctrl_p);
	ts->cpu_idle_sleep_ctrl_p = NULL;
}

/* -----------------------------------------------------------------------------------
 */
static void synaptics_ts_mutex_lock_cpu_sleep_ctrl(void)
{
	mutex_lock(&synaptics_ts_cpu_sleep_ctrl_for_fwupdate_lock);
}

static void synaptics_ts_mutex_unlock_cpu_sleep_ctrl(void)
{
	mutex_unlock(&synaptics_ts_cpu_sleep_ctrl_for_fwupdate_lock);
}

static void synaptics_ts_wake_lock_for_fwupdate(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_mutex_lock_cpu_sleep_ctrl();
	if(ts->cpu_sleep_ctrl_fwupdate_p->wake_lock_for_fwupdate_state == 0){
		wake_lock(&ts->cpu_sleep_ctrl_fwupdate_p->wake_lock_for_fwupdate);
		pm_qos_update_request(&ts->cpu_sleep_ctrl_fwupdate_p->qos_cpu_latency_for_fwupdate, SYNAPTICS_TS_QOS_LATENCY_DEF_VALUE);
		ts->cpu_sleep_ctrl_fwupdate_p->wake_lock_for_fwupdate_state = 1;
	}
	synaptics_ts_mutex_unlock_cpu_sleep_ctrl();
}

static void synaptics_ts_wake_unlock_for_fwupdate(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_mutex_lock_cpu_sleep_ctrl();
	if(ts->cpu_sleep_ctrl_fwupdate_p->wake_lock_for_fwupdate_state != 0){
		wake_unlock(&ts->cpu_sleep_ctrl_fwupdate_p->wake_lock_for_fwupdate);
		pm_qos_update_request(&ts->cpu_sleep_ctrl_fwupdate_p->qos_cpu_latency_for_fwupdate, PM_QOS_DEFAULT_VALUE);
		ts->cpu_sleep_ctrl_fwupdate_p->wake_lock_for_fwupdate_state = 0;
	}
	synaptics_ts_mutex_unlock_cpu_sleep_ctrl();
}

static void synaptics_ts_fwupdate_wake_lock_init( struct synaptics_ts_rmi_spi *ts )
{
	ts->cpu_sleep_ctrl_fwupdate_p = kzalloc(sizeof(struct synaptics_ts_cpu_sleep_ctrl_fwupdate_info), GFP_KERNEL);
	if(ts->cpu_sleep_ctrl_fwupdate_p == NULL){
		SYNAPTICS_TS_LOG_ERR_PRINT("memory allocation error:%s()\n", __func__);
		return;
	}

	wake_lock_init(&ts->cpu_sleep_ctrl_fwupdate_p->wake_lock_for_fwupdate, WAKE_LOCK_SUSPEND, "synaptics_ts_wake_lock_for_fwupdate");
	ts->cpu_sleep_ctrl_fwupdate_p->qos_cpu_latency_for_fwupdate.type = PM_QOS_REQ_ALL_CORES;
	pm_qos_add_request(&ts->cpu_sleep_ctrl_fwupdate_p->qos_cpu_latency_for_fwupdate, PM_QOS_CPU_DMA_LATENCY, PM_QOS_DEFAULT_VALUE);
}

static void synaptics_ts_fwupdate_wake_lock_deinit( struct synaptics_ts_rmi_spi *ts )
{
	pm_qos_remove_request(&ts->cpu_sleep_ctrl_fwupdate_p->qos_cpu_latency_for_fwupdate);
	wake_lock_destroy(&ts->cpu_sleep_ctrl_fwupdate_p->wake_lock_for_fwupdate);

	if(ts->cpu_sleep_ctrl_fwupdate_p)	kfree(ts->cpu_sleep_ctrl_fwupdate_p);
	ts->cpu_sleep_ctrl_fwupdate_p = NULL;
}

/* -----------------------------------------------------------------------------------
 */
#if defined( SYNAPTICS_TS_CHECK_CRC_ERROR_ENABLE )
static void synaptics_ts_func_check_crc_error(struct synaptics_ts_rmi_spi *ts)
{
	u8 buf;
	const unsigned char* fw_data = NULL;
	u8 update = 0;

	#if defined( SYNAPTICS_TS_TPIN_CHECK_ENABLE )
		if(synaptics_ts_tpin_enable_check(ts) != 0){
			return;
		}
	#endif /* SYNAPTICS_TS_TPIN_CHECK_ENABLE */

	if(synaptics_ts_start(ts) == 0){
		synaptics_ts_wait_startup(ts);
	}

	synaptics_ts_fwctl_get_device_status(ts, &buf);

	if((buf & 0x0F) == 4 || (buf & 0x0F) == 5 || (buf & 0x0F) == 6){
		SYNAPTICS_TS_LOG_ERR_PRINT("Touch panel CRC error detect\n");
		update = 1;
	}

	if(synaptics_ts_fwupdate_builtin_enable(ts) == 0){
		SYNAPTICS_TS_LOG_ERR_PRINT("This touch panel is not a panel to be updated. skip FW Update.\n");
		update = 0;
	}

	if(update != 0){
		fw_data = synaptics_ts_fwdata_builtin(ts);
		if(fw_data){
			int ret;
			int retry = 5;
			do{
				ret = synaptics_ts_fw_update(ts, fw_data);
				request_event(ts, SYNAPTICS_TS_EVENT_STOP, 0);
			}while(ret != 0 && (retry-- > 0));
		}
	}

	if(synaptics_ts_start(ts) == 0){
		synaptics_ts_wait_startup(ts);
	}
}
#endif /* if defined( SYNAPTICS_TS_CHECK_CRC_ERROR_ENABLE ) */

/* -----------------------------------------------------------------------------------
 */
static void synaptics_ts_func_lcd_on(struct synaptics_ts_rmi_spi *ts)
{
	request_event(ts, SYNAPTICS_TS_EVENT_WAKEUP, 0);
}

static void synaptics_ts_func_lcd_off(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_filter_dynamic_reset_sleep_process(ts);

	request_event(ts, SYNAPTICS_TS_EVENT_SLEEP, 0);
}

/* -----------------------------------------------------------------------------------
 */
#if defined(SYNAPTICS_TS_BOOT_FWUPDATE_ENABLE)
static void synaptics_ts_func_boot_fw_update(struct synaptics_ts_rmi_spi *ts)
{
	if( synaptics_ts_boot_fwupdate_enable_check(ts) != 0 ){
		u8 buf;
		const unsigned char* fw_data = NULL;
		int ver;
		u8 update = 0;

		if(synaptics_ts_start(ts) == 0){
			synaptics_ts_wait_startup(ts);
		}

		synaptics_ts_fwctl_get_device_status(ts, &buf);

		ver = synaptics_ts_fwver(ts);
		if(ver != synaptics_ts_fwver_builtin(ts)){
			update = 1;
		}

		if((buf & 0x0F) == 4 || (buf & 0x0F) == 5 || (buf & 0x0F) == 6){
			SYNAPTICS_TS_LOG_ERR_PRINT("Touch panel CRC error detect\n");
			update = 1;
		}

		if(synaptics_ts_fwupdate_builtin_enable(ts) == 0){
			SYNAPTICS_TS_LOG_ERR_PRINT("This touch panel is not a panel to be updated. skip FW Update.\n");
			update = 0;
		}

		if(update != 0){
			fw_data = synaptics_ts_fwdata_builtin(ts);
			if(fw_data){
				int ret;
				int retry = 5;
				do{
					ret = synaptics_ts_fw_update(ts, fw_data);
					request_event(ts, SYNAPTICS_TS_EVENT_STOP, 0);
				}while(ret != 0 && (retry-- > 0));
			}
		}
	}

	if(synaptics_ts_start(ts) == 0){
		synaptics_ts_wait_startup(ts);
	}
}
#endif /* SYNAPTICS_TS_BOOT_FWUPDATE_ENABLE */

/* -----------------------------------------------------------------------------------
 */
#if defined( SYNAPTICS_TS_TPIN_CHECK_ENABLE ) || defined( SYNAPTICS_TS_CHECK_CRC_ERROR_ENABLE )
int synaptics_ts_tpin_enable_check(struct synaptics_ts_rmi_spi *ts)
{
	#ifdef CONFIG_OF
		int val;

		if(ts->tpin == 0){
			return 0;
		}

		gpio_request(ts->tpin, "tpin");
		pinctrl_select_state(ts->pinctrl, ts->tpin_state_active);
		mb();
		udelay(10);
		val = gpio_get_value(ts->tpin);
		pinctrl_select_state(ts->pinctrl, ts->tpin_state_suspend);
		gpio_free(ts->tpin);

		if(!val) {
			SYNAPTICS_TS_LOG_ERR_PRINT("Upper unit does not exist.\n");
			return -1;
		}
	#endif /* CONFIG_OF */

	return 0;
}
#endif /* SYNAPTICS_TS_TPIN_CHECK_ENABLE || SYNAPTICS_TS_CHECK_CRC_ERROR_ENABLE */

/* -----------------------------------------------------------------------------------
 */
static void synaptics_ts_func_open(struct synaptics_ts_rmi_spi *ts)
{
	#if defined(SYNAPTICS_TS_BOOT_FWUPDATE_ENABLE)
		synaptics_ts_func_boot_fw_update(ts);
	#else
		if(synaptics_ts_start(ts) == 0){
			synaptics_ts_wait_startup(ts);
		}
	#endif /* SYNAPTICS_TS_BOOT_FWUPDATE_ENABLE */
}

static void synaptics_ts_func_close(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_shutdown(ts);
}

static int synaptics_ts_func_enable(struct synaptics_ts_rmi_spi *ts)
{
	if(synaptics_ts_start(ts) != 0){
		return -EFAULT;
	}
	if(synaptics_ts_wait_startup(ts) != 0){
		return -EFAULT;
	}

	return 0;
}

static void synaptics_ts_func_wakelock_init(struct synaptics_ts_rmi_spi *ts)
{
	ts->work_wake_lock_state = 0;
    wake_lock_init(&ts->work_wake_lock, WAKE_LOCK_SUSPEND, "synaptics_ts_work_wake_lock");
	ts->work_pm_qos_lock_idle.type = PM_QOS_REQ_ALL_CORES;
	pm_qos_add_request(&ts->work_pm_qos_lock_idle, PM_QOS_CPU_DMA_LATENCY, PM_QOS_DEFAULT_VALUE);
}

static void synaptics_ts_func_wakelock_deinit(struct synaptics_ts_rmi_spi *ts)
{
	wake_lock_destroy(&ts->work_wake_lock);
	pm_qos_remove_request(&ts->work_pm_qos_lock_idle);
}

static void synaptics_ts_func_wakelock(struct synaptics_ts_rmi_spi *ts, int on)
{
	if(on){
	    wake_lock(&ts->work_wake_lock);
	    pm_qos_update_request(&ts->work_pm_qos_lock_idle, SYNAPTICS_TS_QOS_LATENCY_DEF_VALUE);
	}else{
		wake_unlock(&ts->work_wake_lock);
	    pm_qos_update_request(&ts->work_pm_qos_lock_idle, PM_QOS_DEFAULT_VALUE);
	}
}

static void synaptics_ts_func_disable(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_shutdown(ts);
}


static void synaptics_ts_func_request_async_complete(void *arg_p)
{
	kfree( arg_p );
}

static void synaptics_ts_func_request_async( struct synaptics_ts_rmi_spi *ts, int event)
{
	struct synaptics_ts_req_msg		*msg_p;
	unsigned long	flags;

	msg_p = (struct synaptics_ts_req_msg *)kzalloc( sizeof( struct synaptics_ts_req_msg ), GFP_KERNEL );
	if ( msg_p == NULL ){
		SYNAPTICS_TS_LOG_ERR_PRINT("Out of memory [event:%d]\n", event);
		return;
	}

	msg_p->complete = synaptics_ts_func_request_async_complete;
	msg_p->event = event;
	msg_p->context = msg_p;
	msg_p->status = -1;

	spin_lock_irqsave( &(ts->queue_lock), flags);
	list_add_tail( &(msg_p->queue), &(ts->queue) );
	spin_unlock_irqrestore( &(ts->queue_lock), flags);
	queue_work(ts->workqueue_p, &(ts->work_data) );
}

static void synaptics_ts_func_request_sync_complete(void *arg_p)
{
	complete( arg_p );
}

static int synaptics_ts_func_request_sync( struct synaptics_ts_rmi_spi *ts, int event)
{
	DECLARE_COMPLETION_ONSTACK(done);
	struct synaptics_ts_req_msg msg;
	unsigned long	flags;

	msg.complete = synaptics_ts_func_request_sync_complete;
	msg.event = event;
	msg.context = &done;
	msg.status = -1;

	spin_lock_irqsave( &(ts->queue_lock), flags);
	list_add_tail( &(msg.queue), &(ts->queue) );
	spin_unlock_irqrestore( &(ts->queue_lock), flags);
	queue_work(ts->workqueue_p, &(ts->work_data) );

	wait_for_completion(&done);

	return msg.status;
}

static void synaptics_ts_overlap_event_check(struct synaptics_ts_rmi_spi *ts)
{
	unsigned long flags;
	struct list_head *list_p;
	int overlap_req_cnt_lcd = -1;

	spin_lock_irqsave( &(ts->queue_lock), flags );
	list_for_each(list_p, &(ts->queue)){
		ts->cur_msg_p = list_entry(list_p, struct synaptics_ts_req_msg, queue);
		spin_unlock_irqrestore( &(ts->queue_lock), flags );

		if( (ts->cur_msg_p->event == SYNAPTICS_TS_FUNC_REQ_EVENT_LCD_ON) ||
			(ts->cur_msg_p->event == SYNAPTICS_TS_FUNC_REQ_EVENT_LCD_OFF) )
		{
			overlap_req_cnt_lcd++;
		}

		spin_lock_irqsave( &(ts->queue_lock), flags );
	}
	spin_unlock_irqrestore( &(ts->queue_lock), flags );

	if( (overlap_req_cnt_lcd > 0) ){
		spin_lock_irqsave( &(ts->queue_lock), flags );
		list_for_each(list_p, &(ts->queue)){
			ts->cur_msg_p = list_entry(list_p, struct synaptics_ts_req_msg, queue);
			spin_unlock_irqrestore( &(ts->queue_lock), flags );

			if(ts->cur_msg_p != NULL){
				if( (ts->cur_msg_p->event == SYNAPTICS_TS_FUNC_REQ_EVENT_LCD_ON) ||
					(ts->cur_msg_p->event == SYNAPTICS_TS_FUNC_REQ_EVENT_LCD_OFF) )
				{
					if(overlap_req_cnt_lcd > 0){
						spin_lock_irqsave( &(ts->queue_lock), flags );
						list_p = list_p->prev;
						list_del_init( &(ts->cur_msg_p->queue) );
						spin_unlock_irqrestore( &(ts->queue_lock), flags );
						ts->cur_msg_p->status = 0;
						if( ts->cur_msg_p->complete ){
							ts->cur_msg_p->complete( ts->cur_msg_p->context );
						}
						overlap_req_cnt_lcd--;
					}
				}
			}else{
			}

			spin_lock_irqsave( &(ts->queue_lock), flags );
		}

		spin_unlock_irqrestore( &(ts->queue_lock), flags );
	}
}

static void synaptics_ts_func_workq( struct work_struct *work_p )
{
	struct synaptics_ts_rmi_spi	*ts;
	unsigned long			flags;

	ts = container_of(work_p, struct synaptics_ts_rmi_spi, work_data);

	spin_lock_irqsave( &(ts->queue_lock), flags );
	while( list_empty( &(ts->queue) ) == 0 ){
		ts->cur_msg_p = list_entry( ts->queue.next, struct synaptics_ts_req_msg, queue);
		list_del_init( &(ts->cur_msg_p->queue) );
		spin_unlock_irqrestore( &(ts->queue_lock), flags );

		synaptics_ts_func_wakelock(ts, 1);

		switch(ts->cur_msg_p->event){
			case SYNAPTICS_TS_FUNC_REQ_EVENT_OPEN:
				if(synaptics_ts_check_suspend_state(ts, SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_OPEN, 0) == 0){
					synaptics_ts_func_open(ts);
				}
				ts->cur_msg_p->status = 0;
				break;

			case SYNAPTICS_TS_FUNC_REQ_EVENT_CLOSE:
				if(synaptics_ts_check_suspend_state(ts, SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_CLOSE, 0) == 0){
					synaptics_ts_func_close(ts);
				}
				ts->cur_msg_p->status = 0;
				break;

			case SYNAPTICS_TS_FUNC_REQ_EVENT_ENABLE:
				if(synaptics_ts_check_suspend_state(ts, SYNAPTICS_TS_DETER_SUSPEND_SPI_PROC_ENABLE, 0) == 0){
					ts->cur_msg_p->status = synaptics_ts_func_enable(ts);
				}else{
					ts->cur_msg_p->status = 0;
				}
				break;

			case SYNAPTICS_TS_FUNC_REQ_EVENT_DISABLE:
				synaptics_ts_func_disable(ts);
				ts->cur_msg_p->status = 0;
				break;

			#if defined( SYNAPTICS_TS_CHECK_CRC_ERROR_ENABLE )
				case SYNAPTICS_TS_FUNC_REQ_EVENT_CHECK_CRC_ERROR:
					synaptics_ts_func_check_crc_error(ts);
					ts->cur_msg_p->status = 0;
					break;
			#endif /* #if defined( SYNAPTICS_TS_CHECK_CRC_ERROR_ENABLE ) */

			case SYNAPTICS_TS_FUNC_REQ_EVENT_LCD_ON:
				synaptics_ts_func_lcd_on(ts);
				ts->cur_msg_p->status = 0;
				break;

			case SYNAPTICS_TS_FUNC_REQ_EVENT_LCD_OFF:
				synaptics_ts_func_lcd_off(ts);
				ts->cur_msg_p->status = 0;
				break;

			#if defined(SYNAPTICS_TS_BOOT_FWUPDATE_ENABLE)
				case SYNAPTICS_TS_FUNC_REQ_BOOT_FW_UPDATE:
					synaptics_ts_func_boot_fw_update(ts);
					ts->cur_msg_p->status = 0;
					break;
			#endif /* SYNAPTICS_TS_BOOT_FWUPDATE_ENABLE */

			default:
				ts->cur_msg_p->status = -1;
				break;
		}

		if( ts->cur_msg_p->complete ){
			ts->cur_msg_p->complete( ts->cur_msg_p->context );
		}

		synaptics_ts_overlap_event_check(ts);

		synaptics_ts_func_wakelock(ts, 0);

		spin_lock_irqsave( &(ts->queue_lock), flags );
	}
	spin_unlock_irqrestore( &(ts->queue_lock), flags );
}

static int synaptics_ts_func_async_init( struct synaptics_ts_rmi_spi *ts)
{
	ts->workqueue_p = alloc_workqueue("TPS_WORK", WQ_UNBOUND, 1);
	if(ts->workqueue_p == NULL){
		return -ENOMEM;
	}
	INIT_WORK( &(ts->work_data), synaptics_ts_func_workq );
	INIT_LIST_HEAD( &(ts->queue) );
	spin_lock_init( &(ts->queue_lock) );
	synaptics_ts_func_wakelock_init(ts);

	return 0;
}

static void synaptics_ts_func_async_deinit( struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_func_wakelock_deinit(ts);
	if(ts->workqueue_p){
		destroy_workqueue(ts->workqueue_p);
	}
}
 
/* -----------------------------------------------------------------------------------
 */
/* ===========================================================================*/
/* ===========================================================================*/
/* ===========================================================================*/
/* -----------------------------------------------------------------------------------
 */
dev_t 					synaptics_ts_if_devid;
struct class*			synaptics_ts_if_class;
struct device*			synaptics_ts_if_device;
struct cdev 			synaptics_ts_if_cdev;
/* -----------------------------------------------------------------------------------
 */
static int synaptics_ts_copy_to_user(u8 *krnl, unsigned long arg, int size, int isCompat)
{
#ifdef CONFIG_COMPAT
	if(isCompat == 1){
		if(copy_to_user(compat_ptr(arg), krnl, size)){
			return -EFAULT;
		}
		return 0;
	}
	else
#endif /* CONFIG_COMPAT */
	{
		if(copy_to_user((u8*)arg, krnl, size)){
			return -EFAULT;
		}
		return 0;
	}
}

static int synaptics_ts_copy_from_user(u8 *krnl, unsigned long arg, int size, int isCompat)
{
#ifdef CONFIG_COMPAT
	if(isCompat == 1){
		if(copy_from_user(krnl, compat_ptr(arg), size)){
			return -EFAULT;
		}
		return 0;
	}
	else
#endif /* CONFIG_COMPAT */
	{
		if(copy_from_user(krnl, (u8*)arg, size)){
			return -EFAULT;
		}
		return 0;
	}
}

static int synaptics_ts_bl_info_copy_to_user(struct synaptics_ts_bootloader_info *krnl, unsigned long arg, int isCompat)
{
#ifdef CONFIG_COMPAT
	if(isCompat == 1){
		int err = 0;
		struct synaptics_ts_compat_bootloader_info *usr = 
			(struct synaptics_ts_compat_bootloader_info __user *) arg;
		
		err |= put_user(krnl->block_size, &usr->block_size);
		err |= put_user(krnl->program_block_num, &usr->program_block_num);
		err |= put_user(krnl->config_block_num, &usr->config_block_num);
		
		if(err){
			SYNAPTICS_TS_LOG_ERR_PRINT("synaptics_ts_bl_info_copy_to_user error[%d]",err);
			return -EFAULT;
		}
		
		return 0;
	}
	else
#endif /* CONFIG_COMPAT */
	{
		int err = 0;
		struct synaptics_ts_bootloader_info *usr = 
			(struct synaptics_ts_bootloader_info __user *) arg;
		
		err |= put_user(krnl->block_size, &usr->block_size);
		err |= put_user(krnl->program_block_num, &usr->program_block_num);
		err |= put_user(krnl->config_block_num, &usr->config_block_num);
		
		if(err){
			SYNAPTICS_TS_LOG_ERR_PRINT("synaptics_ts_bl_info_copy_to_user error[%d]",err);
			return -EFAULT;
		}
		
		return 0;
	}
}


static int synaptics_ts_touch_info_copy_to_user(struct synaptics_ts_touch_info *krnl, unsigned long arg, int isCompat)
{
#ifdef CONFIG_COMPAT
	if(isCompat == 1)
	{
		int i;
		int err = 0;
		struct synaptics_ts_compat_touch_info *usr = 
			(struct synaptics_ts_compat_touch_info __user *) arg;

		err |= put_user(krnl->gs1, &usr->gs1);
		err |= put_user(krnl->gs2, &usr->gs2);
		err |= put_user(krnl->flick_x, &usr->flick_x);
		err |= put_user(krnl->flick_y, &usr->flick_y);
		err |= put_user(krnl->flick_time, &usr->flick_time);
		err |= put_user(krnl->finger_num, &usr->finger_num);
		
		for(i = 0;i < SYNAPTICS_TS_FINGER_MAX;i++){
			err |= put_user(krnl->fingers[i].x, &usr->fingers[i].x);
			err |= put_user(krnl->fingers[i].y, &usr->fingers[i].y);
			err |= put_user(krnl->fingers[i].state, &usr->fingers[i].state);
			err |= put_user(krnl->fingers[i].wx, &usr->fingers[i].wx);
			err |= put_user(krnl->fingers[i].wy, &usr->fingers[i].wy);
			err |= put_user(krnl->fingers[i].z, &usr->fingers[i].z);
		}
		
		if(err){
			return -EFAULT;
		}
		
		return 0;
	}
	else
#endif /* CONFIG_COMPAT */
	{
		int i;
		int err = 0;
		struct synaptics_ts_touch_info *usr = 
			(struct synaptics_ts_touch_info __user *) arg;

		err |= put_user(krnl->gs1, &usr->gs1);
		err |= put_user(krnl->gs2, &usr->gs2);
		err |= put_user(krnl->flick_x, &usr->flick_x);
		err |= put_user(krnl->flick_y, &usr->flick_y);
		err |= put_user(krnl->flick_time, &usr->flick_time);
		err |= put_user(krnl->finger_num, &usr->finger_num);
		
		for(i = 0;i < SYNAPTICS_TS_FINGER_MAX;i++){
			err |= put_user(krnl->fingers[i].x, &usr->fingers[i].x);
			err |= put_user(krnl->fingers[i].y, &usr->fingers[i].y);
			err |= put_user(krnl->fingers[i].state, &usr->fingers[i].state);
			err |= put_user(krnl->fingers[i].wx, &usr->fingers[i].wx);
			err |= put_user(krnl->fingers[i].wy, &usr->fingers[i].wy);
			err |= put_user(krnl->fingers[i].z, &usr->fingers[i].z);
		}
		
		if(err){
			return -EFAULT;
		}
		
		return 0;
	}
}

static int synaptics_ts_io_ctl_param_copy_from_user(struct synaptics_ts_ioctl_param *krnl, unsigned long arg, int isCompat)
{
#ifdef CONFIG_COMPAT
	if(isCompat == 1)
	{
		int err = 0;
		int size = 0;
		__u32 data_usr_ptr = 0;
		struct synaptics_ts_compat_ioctl_param *usr = 
			(struct synaptics_ts_compat_ioctl_param __user *) arg;

		if(!usr){
			return -EINVAL;
		}

		err |= get_user(size, &usr->size);
		err |= get_user(data_usr_ptr, &usr->data);
		if(!err){
			if(size > SYNAPTICS_TS_FWDATA_BLOCK_SIZE_MAX){
				return -EINVAL;
			}

			krnl->size = size;
			if(!data_usr_ptr){
				krnl->data = NULL;
			}else{
				if(krnl->size < 0){
					size = sizeof(int);
				}else{
					size = krnl->size;
				}
				krnl->data = (u8*)kmalloc(size, GFP_KERNEL);
				if(!krnl->data){
					SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error\n", __func__);
					return -ENOMEM;
				}

				if(copy_from_user(krnl->data, compat_ptr(data_usr_ptr), size)){
					SYNAPTICS_TS_LOG_ERR_PRINT("[%s] copy_from_user error\n", __func__);
					kfree(krnl->data);
					return -EFAULT;
				}
			}
		}
		else{
			return -EINVAL;
		}

		return err;
	}
	else
#endif /* CONFIG_COMPAT */
	{
		int err = 0;
		int size = 0;
		unsigned char* data_usr_ptr;
		struct synaptics_ts_ioctl_param *usr = 
			(struct synaptics_ts_ioctl_param __user *) arg;

		if(!usr){
			return -EINVAL;
		}

		err |= get_user(size, &usr->size);
		err |= get_user(data_usr_ptr, &usr->data);
		if(!err){
			if(size > SYNAPTICS_TS_FWDATA_BLOCK_SIZE_MAX){
				return -EINVAL;
			}

			krnl->size = size;
			if(!data_usr_ptr){
				krnl->data = NULL;
			}else{
				if(krnl->size < 0){
					size = sizeof(int);
				}else{
					size = krnl->size;
				}

				krnl->data = (u8*)kmalloc(size, GFP_KERNEL);
				if(!krnl->data){
					SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error\n", __func__);
					return -ENOMEM;
				}

				if(copy_from_user(krnl->data, data_usr_ptr, size)){
					SYNAPTICS_TS_LOG_ERR_PRINT("[%s] copy_from_user error\n", __func__);
					kfree(krnl->data);
					return -EFAULT;
				}
			}
		}
		else{
			return -EINVAL;
		}

		return err;
	}
}

static int synaptics_ts_io_ctl_param_copy_to_user(struct synaptics_ts_ioctl_param *krnl, unsigned long arg, int isCompat)
{
#ifdef CONFIG_COMPAT
	if(isCompat == 1)
	{
		int err = 0;
		int size = 0;
		__u32 data_usr_ptr = 0;
		struct synaptics_ts_compat_ioctl_param *usr = 
			(struct synaptics_ts_compat_ioctl_param __user *) arg;

		if(krnl->data){
			err |= get_user(size, &usr->size);
			err |= get_user(data_usr_ptr, &usr->data);
			if(!err){
				if(copy_to_user(compat_ptr(data_usr_ptr), krnl->data, size)){
					err = -EFAULT;
				}
			}
			else{
				err = -EINVAL;
			}
		}

		return err;
	}
	else
#endif /* CONFIG_COMPAT */
	{
		int err = 0;
		int size = 0;
		unsigned char* data_usr_ptr;
		struct synaptics_ts_ioctl_param *usr = 
			(struct synaptics_ts_ioctl_param __user *) arg;

		if(krnl->data){
			err |= get_user(size, &usr->size);
			err |= get_user(data_usr_ptr, &usr->data);
			if(!err){
				if(copy_to_user(data_usr_ptr, krnl->data, size)){
					err = -EFAULT;
				}
			}
			else{
				err = -EINVAL;
			}
		}

		return err;
	}
}

static void synaptics_ts_io_ctl_param_release(struct synaptics_ts_ioctl_param *krnl)
{
	if(krnl->data){
		kfree(krnl->data);
	}
}

static int synaptics_ts_ioctl_enable(struct synaptics_ts_rmi_spi *ts)
{
	int ret;

	ret = synaptics_ts_func_request_sync(ts, SYNAPTICS_TS_FUNC_REQ_EVENT_ENABLE);

	return ret;
}

static int synaptics_ts_ioctl_disable(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_func_request_sync(ts, SYNAPTICS_TS_FUNC_REQ_EVENT_DISABLE);

	return 0;
}

static int synaptics_ts_ioctl_reset(struct synaptics_ts_rmi_spi *ts)
{
	int power = (ts->state_mgr.state == SYNAPTICS_TS_STATE_IDLE)? 0 : 1;

	if(power == 0){
		synaptics_ts_irq_enable(ts);
	}

	synaptics_ts_reset(ts);
	msleep(SYNAPTICS_TS_HWRESET_WAIT_MS);

	if(power == 0){
		synaptics_ts_irq_disable(ts);
	}

	return 0;
}

static int synaptics_ts_ioctl_softreset(struct synaptics_ts_rmi_spi *ts)
{
	int power = (ts->state_mgr.state == SYNAPTICS_TS_STATE_IDLE)? 0 : 1;

	if(power == 0){
		synaptics_ts_irq_enable(ts);
	}

	if(synaptics_ts_fwctl_soft_reset(ts) != 0){
		return -EFAULT;
	}
	msleep(SYNAPTICS_TS_SWRESET_WAIT_MS);

	if(power == 0){
		synaptics_ts_irq_disable(ts);
	}

	return 0;
}

static int synaptics_ts_ioctl_getver(struct synaptics_ts_rmi_spi *ts, unsigned long arg, int isCompat)
{
	u8  tps_stop_request = 0;
	u16 ver;

	if(0 == arg){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error - arg == 0\n", __func__);
		return -EINVAL;
	}

	if(ts->state_mgr.state == SYNAPTICS_TS_STATE_IDLE){
		tps_stop_request = 1;
	}

	if(0 != synaptics_ts_start(ts)){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error - synaptics_ts_start()\n", __func__);
		return -EFAULT;
	}
	synaptics_ts_wait_startup(ts);

	synaptics_ts_mutex_lock_ctrl();

	ver = synaptics_ts_fwver(ts);

	synaptics_ts_mutex_unlock_ctrl();

	if(tps_stop_request){
		synaptics_ts_shutdown(ts);
	}

	if(synaptics_ts_copy_to_user((u8*)&ver, arg, sizeof(ver), isCompat)){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error - copy_to_user()\n", __func__);
		return -EFAULT;
	}

	return 0;
}

static int synaptics_ts_ioctl_enter_bootloader(struct synaptics_ts_rmi_spi *ts, unsigned long arg, int isCompat)
{
	int rc;
	struct synaptics_ts_bootloader_info info;

	if(0 == arg){
		return -EINVAL;
	}
	request_event(ts, SYNAPTICS_TS_EVENT_STOP, 0);
	rc = synaptics_ts_enter_bootloader(ts);

	if(0 == rc){
		info.block_size        = synaptics_ts_fwctl_loader_get_blocksize(ts);
		info.program_block_num = synaptics_ts_fwctl_loader_get_firm_blocknum(ts);
		info.config_block_num  = synaptics_ts_fwctl_loader_get_config_blocknum(ts);

		if(synaptics_ts_bl_info_copy_to_user(&info, arg, isCompat)){
			return -EFAULT;
		}
	}

	if(rc){
		return -EFAULT;
	}

	return 0;
}



static int synaptics_ts_param_copy_from_user_alloc(struct synaptics_ts_ioctl_param *krnl, int size)
{
	int err = 0;
			
	if(size <= 0){
		krnl->data = (u8*)kmalloc(sizeof(int), GFP_KERNEL);
	}else{
		krnl->data = (u8*)kmalloc(size, GFP_KERNEL);
	}
	if(!krnl->data){
		SYNAPTICS_TS_LOG_ERR_PRINT("error: krnl->data[null]\n");
		return -ENOMEM;
	}
	return err;
}

static int synaptics_ts_ioctl_lockdown_bootloader(struct synaptics_ts_rmi_spi *ts, unsigned long arg, int isCompat)
{
	int rc;
	struct synaptics_ts_ioctl_param param;
	
	param.size = 0x30;
	rc = synaptics_ts_param_copy_from_user_alloc(&param, param.size);
	if(rc){
		return -EFAULT;
	}
	
	rc = synaptics_ts_copy_from_user(param.data, arg, param.size, isCompat);
	if(rc){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error: copy_from_user\n", __func__);
		synaptics_ts_io_ctl_param_release(&param);
		return -EFAULT;
	}

	rc = synaptics_ts_lockdown_bootloader(ts, param.data);

	synaptics_ts_io_ctl_param_release(&param);

	if(rc){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error\n", __func__);
		return -EFAULT;
	}

	return 0;
}


static int synaptics_ts_ioctl_lockdown_bootloader_builtin(struct synaptics_ts_rmi_spi *ts, unsigned long arg)
{
	int position;
	int rc;
	const unsigned char* fw_data = NULL;
	
	position = (int)arg;
	
	if (position < 0 || position > synaptics_ts_fwsize_builtin(ts)) {
		return -EINVAL;
	}

	fw_data = synaptics_ts_fwdata_builtin(ts);
	if(fw_data == NULL){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error - No built-in FW\n", __func__);
		return -EFAULT;
	}
	rc = synaptics_ts_lockdown_bootloader(ts, (u8*)&(fw_data[position]));

	if(rc){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error\n", __func__);
		return -EFAULT;
	}
	
	return 0;
}

static int synaptics_ts_ioctl_erase_flash(struct synaptics_ts_rmi_spi *ts, unsigned long arg)
{
	return synaptics_ts_flash_erase(ts);
}

static int synaptics_ts_ioctl_write_image(struct synaptics_ts_rmi_spi *ts, unsigned long arg, int isCompat)
{
	
	int rc;
	struct synaptics_ts_ioctl_param param;
	
	param.size = synaptics_ts_fwctl_loader_get_blocksize(ts);
	rc = synaptics_ts_param_copy_from_user_alloc(&param, param.size);
	if(rc){
		return -EFAULT;
	}
	
	rc = synaptics_ts_copy_from_user(param.data, arg, param.size, isCompat);
	if(rc){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error - copy_from_user\n", __func__);
		synaptics_ts_io_ctl_param_release(&param);
		return -EFAULT;
	}
	

	if(param.size > SYNAPTICS_TS_FWDATA_BLOCK_SIZE_MAX){
		synaptics_ts_io_ctl_param_release(&param);
		return -EINVAL;
	}

	rc = synaptics_ts_flash_writeImage(ts, param.data);

	synaptics_ts_io_ctl_param_release(&param);

	if(rc){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error\n", __func__);
		return -EFAULT;
	}

	return 0;
}

static int synaptics_ts_ioctl_write_image_builtin(struct synaptics_ts_rmi_spi *ts, unsigned long arg)
{
	int rc;
	int position;
	const unsigned char* fw_data = NULL;

	position = (int)arg;

	if (position < 0 || position > synaptics_ts_fwsize_builtin(ts)) {
		return -EINVAL;
	}

	fw_data = synaptics_ts_fwdata_builtin(ts);
	if(fw_data == NULL){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error - No built-in FW\n", __func__);
		return -EFAULT;
	}
	rc = synaptics_ts_flash_writeImage(ts, (u8*)&(fw_data[position]));

	if(rc){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error\n", __func__);
		return -EFAULT;
	}
	return 0;
}


static int synaptics_ts_ioctl_write_config(struct synaptics_ts_rmi_spi *ts, unsigned long arg, int isCompat)
{
	int rc;
	unsigned long block_size = 0;
	unsigned long config_block_num = 0;
	
	struct synaptics_ts_ioctl_param param;
	
	block_size = synaptics_ts_fwctl_loader_get_blocksize(ts);
	config_block_num = synaptics_ts_fwctl_loader_get_config_blocknum(ts);
	param.size = block_size * config_block_num;
	
	rc = synaptics_ts_param_copy_from_user_alloc(&param, param.size);
	if(rc){
		return -EFAULT;
	}
	
	rc = synaptics_ts_copy_from_user(param.data, arg, param.size, isCompat);
	if(rc){
		synaptics_ts_io_ctl_param_release(&param);
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error - copy_from_user\n", __func__);
		return -EFAULT;
	}

	if(param.size > SYNAPTICS_TS_FWDATA_BLOCK_SIZE_MAX){
		synaptics_ts_io_ctl_param_release(&param);
		return -EINVAL;
	}

	rc = synaptics_ts_flash_writeConfig(ts, param.data);

	synaptics_ts_io_ctl_param_release(&param);

	if(rc){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error\n", __func__);
		return -EFAULT;
	}

	return 0;

}

static int synaptics_ts_ioctl_write_config_builtin(struct synaptics_ts_rmi_spi *ts, unsigned long arg)
{
	int position;
	int rc;
	const unsigned char* fw_data = NULL;

	position = (int)arg;
	
	if (position < 0 || position > synaptics_ts_fwsize_builtin(ts)) {
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error - position\n", __func__);
		return -EINVAL;
	}

	fw_data = synaptics_ts_fwdata_builtin(ts);
	if(fw_data == NULL){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error - No built-in FW\n", __func__);
		return -EFAULT;
	}
	rc = synaptics_ts_flash_writeConfig(ts, (u8*)&(fw_data[position]));

	if(rc){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error\n", __func__);
		return -EFAULT;
	}

	return 0;
}

static int synaptics_ts_ioctl_get_touchinfo(struct synaptics_ts_rmi_spi *ts, unsigned long arg, int isCompat)
{
	int i;
	int fingerMax = synaptics_ts_get_fingermax(ts);
	struct synaptics_ts_touch_info info;

	memcpy(&info, &ts->report_info, sizeof(info));
	for(i = 0;i < fingerMax;i++){
		info.fingers[i].x = info.fingers[i].x * SYNAPTICS_TS_POS_SCALE_X(ts) / 10000;
		info.fingers[i].y = info.fingers[i].y * SYNAPTICS_TS_POS_SCALE_Y(ts) / 10000;
	}

	if(synaptics_ts_touch_info_copy_to_user(&info, arg, isCompat)){
		return -EFAULT;
	}

	return 0;
}

static int synaptics_ts_ioctl_get_touchinfo_untrans(struct synaptics_ts_rmi_spi *ts, unsigned long arg, int isCompat)
{
	if(synaptics_ts_touch_info_copy_to_user(&ts->report_info, arg, isCompat)){
		return -EFAULT;
	}

	return 0;
}

static int synaptics_ts_ioctl_set_touchinfo_mode(struct synaptics_ts_rmi_spi *ts, unsigned long arg)
{
	ts->diag.pos_mode = arg;
	return 0;
}

static int synaptics_ts_ioctl_reg_write_packet(struct synaptics_ts_rmi_spi *ts, unsigned long arg, int isCompat)
{
	struct synaptics_ts_ioctl_param param;

	if(0 == arg || 0 != synaptics_ts_io_ctl_param_copy_from_user(&param, arg, isCompat)){
		return -EINVAL;
	}

	if(param.size < 3){
		synaptics_ts_io_ctl_param_release(&param);
		return -EINVAL;
	}
	
	if(M_WRITE_PACKET_FUNC(ts->fwctl_p, param.data[0] << 0x08 | param.data[1], &param.data[2], (param.size - 2))){
		synaptics_ts_io_ctl_param_release(&param);
		return -EFAULT;
	}

	synaptics_ts_io_ctl_param_release(&param);
	return 0;
}

static int synaptics_ts_ioctl_reg_read_packet(struct synaptics_ts_rmi_spi *ts, unsigned long arg, int isCompat)
{
	u8 buf[0x100];
	struct synaptics_ts_ioctl_param param;

	if(0 == arg || 0 != synaptics_ts_io_ctl_param_copy_from_user(&param, arg, isCompat)){
		return -EINVAL;
	}

	if(param.size < 2 || param.size > 0x100){
		synaptics_ts_io_ctl_param_release(&param);
		return -EINVAL;
	}
	
	if(M_READ_PACKET_FUNC(ts->fwctl_p, param.data[0] << 0x08 | param.data[1], buf, param.size)){
		synaptics_ts_io_ctl_param_release(&param);
		return -EFAULT;
	}

	memcpy(param.data, buf, param.size);
	if(synaptics_ts_io_ctl_param_copy_to_user(&param, arg, isCompat)){
		synaptics_ts_io_ctl_param_release(&param);
		return -EFAULT;
	}

	synaptics_ts_io_ctl_param_release(&param);
	return 0;
}

static int synaptics_ts_ioctl_tm_start(struct synaptics_ts_rmi_spi *ts, unsigned long arg)
{
	ts->diag.tm_mode = SYNAPTICS_TS_FWTESTMODE_V01;
	if(0 != request_event(ts, SYNAPTICS_TS_EVENT_STARTTM, arg)){
		return -EFAULT;
	}
	return 0;
}

static int synaptics_ts_ioctl_tm_stop(struct synaptics_ts_rmi_spi *ts)
{
	if(0 != request_event(ts, SYNAPTICS_TS_EVENT_STOPTM, 0)){
		return -EFAULT;
	}
	return 0;
}

static int synaptics_ts_ioctl_get_baseline(struct synaptics_ts_rmi_spi *ts, unsigned long arg, int isCompat)
{
	synaptics_ts_read_tmdata(ts, SYNAPTICS_TS_TMMODE_BASELINE);
	if(synaptics_ts_copy_to_user((u8*)ts->diag.tm_data, arg,
		synaptics_ts_get_tm_rxsize(ts) * synaptics_ts_get_tm_txsize(ts) * 2, isCompat)){
		return -EFAULT;
	}
	return 0;
}

static int synaptics_ts_ioctl_get_baseline_raw(struct synaptics_ts_rmi_spi *ts, unsigned long arg, int isCompat)
{
	synaptics_ts_read_tmdata(ts, SYNAPTICS_TS_TMMODE_BASELINE_RAW);
	if(synaptics_ts_copy_to_user((u8*)ts->diag.tm_data, arg,
		synaptics_ts_get_tm_rxsize(ts) * synaptics_ts_get_tm_txsize(ts) * 2, isCompat)){
		return -EFAULT;
	}
	return 0;
}

static int synaptics_ts_ioctl_get_frameline(struct synaptics_ts_rmi_spi *ts, unsigned long arg, int isCompat)
{
	synaptics_ts_read_tmdata(ts, SYNAPTICS_TS_TMMODE_FRAMELINE);
	if(synaptics_ts_copy_to_user((u8*)ts->diag.tm_data, arg,
		synaptics_ts_get_tm_rxsize(ts) * synaptics_ts_get_tm_txsize(ts) * 2, isCompat)){
		return -EFAULT;
	}
	return 0;
}

static int synaptics_ts_ioctl_get_hybrid_adc(struct synaptics_ts_rmi_spi *ts, unsigned long arg, int isCompat)
{
	synaptics_ts_read_tmdata(ts, SYNAPTICS_TS_TMMODE_HYBRID_ADC);
	if(synaptics_ts_copy_to_user((u8*)ts->diag.tm_data, arg,
		(synaptics_ts_get_tm_rxsize(ts) + synaptics_ts_get_tm_txsize(ts)) * 4, isCompat)){
		return -EFAULT;
	}
	return 0;
}

static int synaptics_ts_ioctl_get_adc_range(struct synaptics_ts_rmi_spi *ts, unsigned long arg, int isCompat)
{
	synaptics_ts_read_tmdata(ts, SYNAPTICS_TS_TMMODE_ADC_RANGE);
	if(synaptics_ts_copy_to_user((u8*)ts->diag.tm_data, arg,
		synaptics_ts_get_tm_rxsize(ts) * synaptics_ts_get_tm_txsize(ts) * 2, isCompat)){
		return -EFAULT;
	}
	return 0;
}

static int synaptics_ts_ioctl_rezero(struct synaptics_ts_rmi_spi *ts, unsigned long arg)
{
	synaptics_ts_mutex_lock_ctrl();

	if(ts->poll_info.boot_rezero_flag == 0){
		ts->poll_info.boot_rezero_flag = 1;
			synaptics_ts_rezero_request(ts,
								 SYNAPTICS_TS_REZERO_REQUEST_REZERO,
								 SYNAPTICS_TS_REZERO_TRIGGER_BOOT);
	}

	synaptics_ts_mutex_unlock_ctrl();

	return 0;
}

static int synaptics_ts_ioctl_tmf05_start(struct synaptics_ts_rmi_spi *ts, unsigned long arg)
{
	ts->diag.tm_mode = synaptics_ts_fwctl_get_tm_mode(ts);

	if(0 != request_event(ts, SYNAPTICS_TS_EVENT_STARTTM, arg)){
		return -EFAULT;
	}
	return 0;
}

static int synaptics_ts_ioctl_getver_builtin(struct synaptics_ts_rmi_spi *ts, unsigned long arg, int isCompat)
{
	u16 ver = synaptics_ts_fwver_builtin(ts);

	if(synaptics_ts_fwupdate_builtin_enable(ts) == 0){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error - No built-in FW for this panel\n", __func__);
		return -EFAULT;
	}
	if(synaptics_ts_fwdata_builtin(ts) == NULL){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error - No built-in FW\n", __func__);
		return -EFAULT;
	}
	if(0 == arg){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error - arg == 0\n", __func__);
		return -EINVAL;
	}

	if(synaptics_ts_copy_to_user((u8*)&ver, arg, sizeof(ver), isCompat)){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error - copy_to_user()\n", __func__);
		return -EFAULT;
	}

	return 0;
}

#if defined( CONFIG_SHARP_SMEM_CUST )
static int synaptics_ts_ioctl_get_smem_baseline(struct synaptics_ts_rmi_spi *ts, unsigned long arg, int isCompat)
{
	sharp_smem_common_type *smemdata = sh_smem_get_common_address();

	if(!smemdata){
		return -EFAULT;
	}

	if(synaptics_ts_copy_to_user((u8*)(smemdata->shdiag_TpsBaseLineTbl), arg,
		synaptics_ts_get_tm_rxsize(ts) * synaptics_ts_get_tm_txsize(ts) * 2, isCompat)){
		return -EFAULT;
	}
	return 0;
}
#endif /* #if defined( CONFIG_SHARP_SMEM_CUST ) */

static int synaptics_ts_ioctl_baseline_offset_disable(struct synaptics_ts_rmi_spi *ts)
{
	int ret;
	
	synaptics_ts_mutex_lock_ctrl();

	ret = synaptics_ts_baseline_offset_disable(ts);

	synaptics_ts_mutex_unlock_ctrl();

	return ret;
}

#if defined( SYNAPTICS_TS_CHECK_CRC_ERROR_ENABLE )
static int synaptics_ts_ioctl_check_crc_error(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_func_request_sync(ts, SYNAPTICS_TS_FUNC_REQ_EVENT_CHECK_CRC_ERROR);

	return 0;
}
#endif /* if defined( SYNAPTICS_TS_CHECK_CRC_ERROR_ENABLE ) */

static int synaptics_ts_ioctl_get_serial_number(struct synaptics_ts_rmi_spi *ts, unsigned long arg, int isCompat)
{
	int ret;
	u8 serial_number[SYNAPTICS_TS_READ_SERIAL_NUMBER_SIZE+1] = {0};

	if(0 == arg){
		SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error - arg == 0\n", __func__);
		return -EINVAL;
	}

	synaptics_ts_mutex_lock_ctrl();

	ret = synaptics_ts_get_serial_number(ts, serial_number);

	synaptics_ts_mutex_unlock_ctrl();

	if(!ret){
		if(synaptics_ts_copy_to_user(serial_number, arg, sizeof(serial_number), isCompat)){
			SYNAPTICS_TS_LOG_ERR_PRINT("[%s] error - copy_to_user()\n", __func__);
			return -EFAULT;
		}
	}
	
	return (ret == 0)? 0 : -EFAULT;
}


static int synaptics_ts_ioctl_get_serial_number_size(struct synaptics_ts_rmi_spi *ts)
{
	return SYNAPTICS_TS_READ_SERIAL_NUMBER_SIZE;
}

/* -----------------------------------------------------------------------------------
 */
static int synaptics_ts_if_open(struct inode *inode, struct file *file)
{
	return 0;
}

static int synaptics_ts_if_release(struct inode *inode, struct file *file)
{
	return 0;
}

static ssize_t synaptics_ts_if_read(struct file *file, char *buf, size_t count, loff_t *pos)
{
	int i;
	int fingerMax;
	struct synaptics_ts_touch_info info;
	struct synaptics_ts_rmi_spi *ts = gSynaptics_ts;


	if(NULL == ts){
		return -EFAULT;
	}
	fingerMax = synaptics_ts_get_fingermax(ts);

	wait_event_interruptible(ts->diag.wait, ts->diag.event == 1);

	memcpy(&info, &ts->report_info, sizeof(info));
	if(ts->diag.pos_mode == TPSDEV_TOUCHINFO_MODE_LCDSIZE){
		for(i = 0;i < fingerMax;i++){
			info.fingers[i].x = info.fingers[i].x * SYNAPTICS_TS_POS_SCALE_X(ts) / 10000;
			info.fingers[i].y = info.fingers[i].y * SYNAPTICS_TS_POS_SCALE_Y(ts) / 10000;
		}
	}
	if(copy_to_user((u8*)buf, (u8*)&info, sizeof(info))){
		return -EFAULT;
	}

	ts->diag.event = 0;
	return sizeof(ts->report_info);
}

static unsigned int synaptics_ts_if_poll(struct file *file, poll_table *wait)
{
	int ret;
	struct synaptics_ts_rmi_spi *ts = gSynaptics_ts;


	if(NULL == ts){
		return POLLERR;
	}

	ret = wait_event_interruptible_timeout(ts->diag.wait,
			ts->diag.event == 1,
			msecs_to_jiffies(SYNAPTICS_TS_DIAGPOLL_TIME));

	if(0 != ret){
		return POLLIN | POLLRDNORM;
	}

	return 0;
}

static long synaptics_ts_if_ioctl_cmd(struct synaptics_ts_rmi_spi *ts, unsigned int cmd, unsigned long arg, int isCompat)
{
	int	rc = 0;

	switch(cmd){
	case TPSDEV_ENABLE: 				rc = synaptics_ts_ioctl_enable(ts);					break;
	case TPSDEV_DISABLE:				rc = synaptics_ts_ioctl_disable(ts);					break;
	case TPSDEV_RESET:					rc = synaptics_ts_ioctl_reset(ts);						break;
	case TPSDEV_SOFT_RESET:				rc = synaptics_ts_ioctl_softreset(ts);					break;
	case TPSDEV_GET_FW_VERSION:			rc = synaptics_ts_ioctl_getver(ts, arg, isCompat);		break;
	case TPSDEV_ENTER_BOOTLOADER:		rc = synaptics_ts_ioctl_enter_bootloader(ts, arg, isCompat);	break;
	case TPSDEV_LOCKDOWN_BOOTLOADER:	rc = synaptics_ts_ioctl_lockdown_bootloader(ts, arg, isCompat);	break;
	case TPSDEV_LOCKDOWN_BOOTLOADER_BUILTIN:	rc = synaptics_ts_ioctl_lockdown_bootloader_builtin(ts, arg);	break;
	case TPSDEV_ERASE_FLASE:			rc = synaptics_ts_ioctl_erase_flash(ts, arg);			break;
	case TPSDEV_WRITE_IMAGE:			rc = synaptics_ts_ioctl_write_image(ts, arg, isCompat);	break;
	case TPSDEV_WRITE_IMAGE_BUILTIN:	rc = synaptics_ts_ioctl_write_image_builtin(ts, arg);	break;
	case TPSDEV_WRITE_CONFIG:			rc = synaptics_ts_ioctl_write_config(ts, arg, isCompat);	break;
	case TPSDEV_WRITE_CONFIG_BUILTIN:	rc = synaptics_ts_ioctl_write_config_builtin(ts, arg);	break;
	case TPSDEV_GET_TOUCHINFO:			rc = synaptics_ts_ioctl_get_touchinfo(ts, arg, isCompat);	break;
	case TPSDEV_GET_TOUCHINFO_UNTRANS:	rc = synaptics_ts_ioctl_get_touchinfo_untrans(ts, arg, isCompat);break;
	case TPSDEV_SET_TOUCHMONITOR_MODE:	rc = synaptics_ts_ioctl_set_touchinfo_mode(ts, arg);	break;
	case TPSDEV_START_TM:				rc = synaptics_ts_ioctl_tm_start(ts, arg);				break;
	case TPSDEV_STOP_TM:				rc = synaptics_ts_ioctl_tm_stop(ts);					break;
	case TPSDEV_GET_BASELINE:			rc = synaptics_ts_ioctl_get_baseline(ts, arg, isCompat);	break;
	case TPSDEV_GET_FRAMELINE:			rc = synaptics_ts_ioctl_get_frameline(ts, arg, isCompat);	break;
	case TPSDEV_REZERO:					rc = synaptics_ts_ioctl_rezero(ts, arg);				break;
	case TPSDEV_START_TM_F05:			rc = synaptics_ts_ioctl_tmf05_start(ts, arg);			break;
	case TPSDEV_GET_FW_VERSION_BUILTIN:	rc = synaptics_ts_ioctl_getver_builtin(ts, arg, isCompat);	break;
#if defined( CONFIG_SHARP_SMEM_CUST )
	case TPSDEV_GET_SMEM_BASELINE:		rc = synaptics_ts_ioctl_get_smem_baseline(ts, arg, isCompat);	break;
#endif /* #if defined( CONFIG_SHARP_SMEM_CUST ) */
	case TPSDEV_READ_REG_PACKET:		rc = synaptics_ts_ioctl_reg_read_packet(ts, arg, isCompat);	break;
	case TPSDEV_WRITE_REG_PACKET:		rc = synaptics_ts_ioctl_reg_write_packet(ts, arg, isCompat);	break;
	case TPSDEV_GET_BASELINE_RAW:		rc = synaptics_ts_ioctl_get_baseline_raw(ts, arg, isCompat);	break;
	case TPSDEV_BASELINE_OFFSET_DISABLE:rc = synaptics_ts_ioctl_baseline_offset_disable(ts); 	break;
#if defined( SYNAPTICS_TS_CHECK_CRC_ERROR_ENABLE )
	case TPSDEV_CHECK_CRC_ERROR:		rc = synaptics_ts_ioctl_check_crc_error(ts); 			break;
#endif /* if defined( SYNAPTICS_TS_CHECK_CRC_ERROR_ENABLE ) */
	case TPSDEV_GET_SERIAL_NUMBER:	rc = synaptics_ts_ioctl_get_serial_number(ts, arg, isCompat);	break;
	case TPSDEV_GET_SERIAL_NUMBER_SIZE:	rc = synaptics_ts_ioctl_get_serial_number_size(ts);	break;
	case TPSDEV_GET_HYBRID_ADC:			rc = synaptics_ts_ioctl_get_hybrid_adc(ts, arg, isCompat);	break;
	case TPSDEV_GET_ADC_RANGE:			rc = synaptics_ts_ioctl_get_adc_range(ts, arg, isCompat);	break;

	default:
		rc = -ENOIOCTLCMD;
		break;
	}

	return rc;
}

static long synaptics_ts_if_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	int	rc = 0;
	struct synaptics_ts_rmi_spi *ts = gSynaptics_ts;
	int isCompat = 0;

	if(ts == NULL){
		return -EFAULT;
	}

	rc = synaptics_ts_if_ioctl_cmd(ts, cmd, arg, isCompat);
	
	return rc;
}

#ifdef CONFIG_COMPAT
static long synaptics_ts_if_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	int	rc = 0;
	struct synaptics_ts_rmi_spi *ts = gSynaptics_ts;
	int isCompat = 1;

	if(ts == NULL){
		return -EFAULT;
	}

	switch(cmd){
	case COMPAT_TPSDEV_ENTER_BOOTLOADER:		cmd = TPSDEV_ENTER_BOOTLOADER;		break;
	case COMPAT_TPSDEV_LOCKDOWN_BOOTLOADER:		cmd = TPSDEV_LOCKDOWN_BOOTLOADER;	break;
	case COMPAT_TPSDEV_WRITE_IMAGE:				cmd = TPSDEV_WRITE_IMAGE;			break;
	case COMPAT_TPSDEV_WRITE_CONFIG:			cmd = TPSDEV_WRITE_CONFIG;			break;
	case COMPAT_TPSDEV_READ_REG_PACKET:			cmd = TPSDEV_READ_REG_PACKET;		break;
	case COMPAT_TPSDEV_WRITE_REG_PACKET:		cmd = TPSDEV_WRITE_REG_PACKET;		break;
	case COMPAT_TPSDEV_GET_TOUCHINFO:			cmd = TPSDEV_GET_TOUCHINFO;			break;
	case COMPAT_TPSDEV_GET_TOUCHINFO_UNTRANS:	cmd = TPSDEV_GET_TOUCHINFO_UNTRANS;	break;
	case COMPAT_TPSDEV_GET_BASELINE:			cmd = TPSDEV_GET_BASELINE;			break;
	case COMPAT_TPSDEV_GET_FRAMELINE:			cmd = TPSDEV_GET_FRAMELINE;			break;
	case COMPAT_TPSDEV_GET_SMEM_BASELINE:		cmd = TPSDEV_GET_SMEM_BASELINE;		break;
	case COMPAT_TPSDEV_GET_BASELINE_RAW:		cmd = TPSDEV_GET_BASELINE_RAW;		break;
	case COMPAT_TPSDEV_GET_SERIAL_NUMBER:		cmd = TPSDEV_GET_SERIAL_NUMBER;		break;
	case COMPAT_TPSDEV_GET_HYBRID_ADC:			cmd = TPSDEV_GET_HYBRID_ADC;		break;
	case COMPAT_TPSDEV_GET_ADC_RANGE:			cmd = TPSDEV_GET_ADC_RANGE;			break;
	}

	rc = synaptics_ts_if_ioctl_cmd(ts, cmd, arg, isCompat);
	
	return rc;
}
#endif /* CONFIG_COMPAT */

static const struct file_operations synaptics_ts_if_fileops = {
	.owner   = THIS_MODULE,
	.open    = synaptics_ts_if_open,
	.release = synaptics_ts_if_release,
	.read    = synaptics_ts_if_read,
	.poll    = synaptics_ts_if_poll,
	.unlocked_ioctl   = synaptics_ts_if_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl =	synaptics_ts_if_compat_ioctl,
#endif /* CONFIG_COMPAT */
};

static int synaptics_ts_if_init(void)
{
	int rc;

	rc = alloc_chrdev_region(&synaptics_ts_if_devid, 0, 1, SYNAPTICS_TS_IF_DEVNAME);
	if(rc < 0){
		SYNAPTICS_TS_LOG_ERR_PRINT(":alloc_chrdev_region error\n");
		return rc;
	}

	synaptics_ts_if_class = class_create(THIS_MODULE, SYNAPTICS_TS_IF_DEVNAME);
	if (IS_ERR(synaptics_ts_if_class)) {
		rc = PTR_ERR(synaptics_ts_if_class);
		SYNAPTICS_TS_LOG_ERR_PRINT(":class_create error\n");
		goto error_vid_class_create;
	}

	synaptics_ts_if_device = device_create(synaptics_ts_if_class, NULL,
								synaptics_ts_if_devid, &synaptics_ts_if_cdev,
								SYNAPTICS_TS_DEVNAME);
	if (IS_ERR(synaptics_ts_if_device)) {
		rc = PTR_ERR(synaptics_ts_if_device);
		SYNAPTICS_TS_LOG_ERR_PRINT(":device_create error\n");
		goto error_vid_class_device_create;
	}

	cdev_init(&synaptics_ts_if_cdev, &synaptics_ts_if_fileops);
	synaptics_ts_if_cdev.owner = THIS_MODULE;
	rc = cdev_add(&synaptics_ts_if_cdev, synaptics_ts_if_devid, 1);
	if(rc < 0){
		SYNAPTICS_TS_LOG_ERR_PRINT(":cdev_add error\n");
		goto err_via_cdev_add;
	}

	return 0;

err_via_cdev_add:
	cdev_del(&synaptics_ts_if_cdev);
error_vid_class_device_create:
	class_destroy(synaptics_ts_if_class);
error_vid_class_create:
	unregister_chrdev_region(synaptics_ts_if_devid, 1);

	return rc;
}

static void synaptics_ts_if_exit(void)
{
	cdev_del(&synaptics_ts_if_cdev);
	class_destroy(synaptics_ts_if_class);
	unregister_chrdev_region(synaptics_ts_if_devid, 1);
}

/* ===========================================================================*/
/* ===========================================================================*/
/* ===========================================================================*/
/* -----------------------------------------------------------------------------------
 */
#define SYNAPTICS_TS_HWRESET_TIME_US					1
#define SYNAPTICS_TS_HWRESET_AFTER_TIME_MS				1
#define SYNAPTICS_TS_HWRESET_WAIT_MS					290

static struct regulator *synaptics_ts_esd_vddh = NULL;
static struct synaptics_ts_esd_regulator_info synaptics_ts_devctl_esd_regulator_info = {0};
static struct synaptics_ts_esd_regulator_info *synaptics_ts_devctl_esd_regulator_info_p = NULL;

SYNAPTICS_TS_PARAM_DEF( SYNAPTICS_TS_ESD_REGULATOR_RESET_SLEEPTIME, 	100  );

/* -----------------------------------------------------------------------------------
 */
static int synaptics_ts_device_setup(int irq, int rst)
{
    int rc = 0;

    rc = gpio_request(rst, "synaptics_ts_rst");
    if (rc) {
        SYNAPTICS_TS_LOG_ERR_PRINT("%s() request gpio failed (rst)\n", __func__);
        return rc;
    }

    return 0;
}

static void synaptics_ts_device_teardown(int irq, int rst)
{
    gpio_free(rst);
}

static void synaptics_ts_device_reset(int rst)
{
	gpio_set_value(rst, 0);
	mb();
	udelay(SYNAPTICS_TS_HWRESET_TIME_US);

	gpio_set_value(rst, 1);
	mdelay(SYNAPTICS_TS_HWRESET_AFTER_TIME_MS);
}

static void synaptics_ts_device_sleep(struct device* dev)
{
	int ret = 0;
	int enabled = 0;
	struct regulator *reg;

	reg = devm_regulator_get(dev, SYNAPTICS_TS_VREG_ID_VDDH);
	if (IS_ERR(reg)) {
		SYNAPTICS_TS_LOG_ERR_PRINT("Unable to get %s regulator\n", SYNAPTICS_TS_VREG_ID_VDDH);
		return;
	}

	enabled = regulator_is_enabled(reg);
	if(enabled == 0){
		ret = regulator_enable(reg);
		enabled = regulator_is_enabled(reg);
	}

	if (enabled){
		ret = regulator_set_mode(reg, REGULATOR_MODE_IDLE);
		if (ret != 0) {
			SYNAPTICS_TS_LOG_ERR_PRINT("Unable to set mode. ret[%d]\n", ret);
		}
	}else{
		SYNAPTICS_TS_LOG_ERR_PRINT("%s regulator is not enabled\n", SYNAPTICS_TS_VREG_ID_VDDH);
	}

	if(ret != 0) {
		SYNAPTICS_TS_LOG_ERR_PRINT("regulator_set_mode fail, ret=%d, mode=%d\n", ret, REGULATOR_MODE_IDLE);
	}

	regulator_put(reg);
}

static void synaptics_ts_device_wakeup(struct device* dev)
{
	int ret = 0;
	int enabled = 0;
	struct regulator *reg;

	reg = devm_regulator_get(dev, SYNAPTICS_TS_VREG_ID_VDDH);
	if (IS_ERR(reg)) {
		SYNAPTICS_TS_LOG_ERR_PRINT("Unable to get %s regulator\n", SYNAPTICS_TS_VREG_ID_VDDH);
		return;
	}

	enabled = regulator_is_enabled(reg);
	if(enabled == 0){
		ret = regulator_enable(reg);
		enabled = regulator_is_enabled(reg);
	}

	if (enabled){
		ret = regulator_set_mode(reg, REGULATOR_MODE_NORMAL);
		if (ret != 0) {
			SYNAPTICS_TS_LOG_ERR_PRINT("Unable to set mode. ret[%d]\n", ret);
		}
	}else{
		SYNAPTICS_TS_LOG_ERR_PRINT("%s regulator is not enabled\n", SYNAPTICS_TS_VREG_ID_VDDH);
	}

	if(ret != 0) {
		SYNAPTICS_TS_LOG_ERR_PRINT("regulator_set_mode fail, ret=%d, mode=%d\n", ret, REGULATOR_MODE_NORMAL);
	}

	regulator_put(reg);
}
void synaptics_ts_esd_regulator_reset(void)
{
	int ret;

	if(synaptics_ts_esd_vddh == NULL || synaptics_ts_devctl_esd_regulator_info_p == NULL){
		SYNAPTICS_TS_LOG_ERR_PRINT("synaptics_ts_esd_regulator_reset Err synaptics_ts_esd_vddh=%p synaptics_ts_devctl_esd_regulator_info_p=%p", synaptics_ts_esd_vddh, synaptics_ts_devctl_esd_regulator_info_p);
		return;
	}

	gpio_set_value(synaptics_ts_devctl_esd_regulator_info_p->rst_pin, 0);

	gpio_request(synaptics_ts_devctl_esd_regulator_info_p->tp_spi_mosi, "TP_SPI_MOSI");
	gpio_request(synaptics_ts_devctl_esd_regulator_info_p->tp_spi_miso, "TP_SPI_MISO");
	gpio_request(synaptics_ts_devctl_esd_regulator_info_p->tp_spi_cs_n, "TP_SPI_CS_N");
	gpio_request(synaptics_ts_devctl_esd_regulator_info_p->tp_spi_clk, "TP_SPI_CLK");

	pinctrl_select_state(synaptics_ts_devctl_esd_regulator_info_p->pinctrl, synaptics_ts_devctl_esd_regulator_info_p->esd_gpio);

	ret = regulator_is_enabled(synaptics_ts_esd_vddh);
	if(ret == 0){
		ret = regulator_enable(synaptics_ts_esd_vddh);
		if (ret){
			SYNAPTICS_TS_LOG_ERR_PRINT("regulator vddh enable check Err[%d]",ret);
		}
	}

	gpio_request(synaptics_ts_devctl_esd_regulator_info_p->tp_pwr_en, "TP_PWR_EN");
	gpio_set_value(synaptics_ts_devctl_esd_regulator_info_p->tp_pwr_en, 0);
	gpio_free(synaptics_ts_devctl_esd_regulator_info_p->tp_pwr_en);

	ret = regulator_disable(synaptics_ts_esd_vddh);
	if (ret){
		SYNAPTICS_TS_LOG_ERR_PRINT("regulator vddh disable Err[%d]",ret);
	}

	msleep(SYNAPTICS_TS_ESD_REGULATOR_RESET_SLEEPTIME);

	ret = regulator_enable(synaptics_ts_esd_vddh);
	if (ret){
		SYNAPTICS_TS_LOG_ERR_PRINT("regulator vddh enable Err[%d]",ret);
	}
	gpio_request(synaptics_ts_devctl_esd_regulator_info_p->tp_pwr_en, "TP_PWR_EN");
	gpio_set_value(synaptics_ts_devctl_esd_regulator_info_p->tp_pwr_en, 1);
	gpio_free(synaptics_ts_devctl_esd_regulator_info_p->tp_pwr_en);

	pinctrl_select_state(synaptics_ts_devctl_esd_regulator_info_p->pinctrl, synaptics_ts_devctl_esd_regulator_info_p->esd_spi);

	gpio_free(synaptics_ts_devctl_esd_regulator_info_p->tp_spi_mosi);
	gpio_free(synaptics_ts_devctl_esd_regulator_info_p->tp_spi_miso);
	gpio_free(synaptics_ts_devctl_esd_regulator_info_p->tp_spi_cs_n);
	gpio_free(synaptics_ts_devctl_esd_regulator_info_p->tp_spi_clk);
}

void synaptics_ts_esd_regulator_get(void)
{
	if(synaptics_ts_esd_vddh != NULL || synaptics_ts_devctl_esd_regulator_info_p == NULL){
		SYNAPTICS_TS_LOG_ERR_PRINT("synaptics_ts_esd_regulator_get Err synaptics_ts_esd_vddh=%p synaptics_ts_devctl_esd_regulator_info_p=%p", synaptics_ts_esd_vddh, synaptics_ts_devctl_esd_regulator_info_p);
		return ;
	}

	synaptics_ts_esd_vddh = devm_regulator_get(synaptics_ts_devctl_esd_regulator_info_p->dev, SYNAPTICS_TS_VREG_ID_VDDH);

	if (IS_ERR(synaptics_ts_esd_vddh)) {
		SYNAPTICS_TS_LOG_ERR_PRINT("regulator_get vddh Err");
		synaptics_ts_esd_vddh = NULL;
		return;
	}
}

void synaptics_ts_esd_regulator_put(void)
{
	if(synaptics_ts_esd_vddh == NULL){
		SYNAPTICS_TS_LOG_ERR_PRINT("synaptics_ts_esd_regulator_put vddh Err synaptics_ts_esd_vddh=%p", synaptics_ts_esd_vddh);
	}
	else{
		regulator_put(synaptics_ts_esd_vddh);
		synaptics_ts_esd_vddh = NULL;
	}
}

void synaptics_ts_esd_regulator_init(struct synaptics_ts_esd_regulator_info *esd_regulator_info)
{
	int ret;

	if(synaptics_ts_esd_vddh)
	{
		return ;
	}

	if(	esd_regulator_info->dev == NULL ||
		IS_ERR_OR_NULL(esd_regulator_info->pinctrl) ||
		IS_ERR_OR_NULL(esd_regulator_info->esd_spi) ||
		IS_ERR_OR_NULL(esd_regulator_info->esd_gpio) )
	{
		SYNAPTICS_TS_LOG_ERR_PRINT("esd_regulator_info param init error");
		return ;
	}
	memcpy(&synaptics_ts_devctl_esd_regulator_info, esd_regulator_info, sizeof(synaptics_ts_devctl_esd_regulator_info));
	synaptics_ts_devctl_esd_regulator_info_p = &synaptics_ts_devctl_esd_regulator_info;

	synaptics_ts_esd_vddh = devm_regulator_get(synaptics_ts_devctl_esd_regulator_info_p->dev, SYNAPTICS_TS_VREG_ID_VDDH);

	if (IS_ERR(synaptics_ts_esd_vddh)) {
		SYNAPTICS_TS_LOG_ERR_PRINT("regulator_init vddh Err");
		synaptics_ts_esd_vddh = NULL;
		return;
	}

	ret = regulator_is_enabled(synaptics_ts_esd_vddh);
	if(ret == 0){
		ret = regulator_enable(synaptics_ts_esd_vddh);
		if (ret){
			SYNAPTICS_TS_LOG_ERR_PRINT("regulator_enable vddh Err[%d]",ret);
		}
	}

	regulator_put(synaptics_ts_esd_vddh);
	synaptics_ts_esd_vddh = NULL;


	gpio_request(synaptics_ts_devctl_esd_regulator_info_p->tp_pwr_en, "TP_PWR_EN");
	gpio_set_value(synaptics_ts_devctl_esd_regulator_info_p->tp_pwr_en, 1);
	gpio_free(synaptics_ts_devctl_esd_regulator_info_p->tp_pwr_en);


	gpio_request(synaptics_ts_devctl_esd_regulator_info_p->tp_spi_mosi, "TP_SPI_MOSI");
	gpio_request(synaptics_ts_devctl_esd_regulator_info_p->tp_spi_miso, "TP_SPI_MISO");
	gpio_request(synaptics_ts_devctl_esd_regulator_info_p->tp_spi_cs_n, "TP_SPI_CS_N");
	gpio_request(synaptics_ts_devctl_esd_regulator_info_p->tp_spi_clk, "TP_SPI_CLK");

	pinctrl_select_state(synaptics_ts_devctl_esd_regulator_info_p->pinctrl, synaptics_ts_devctl_esd_regulator_info_p->esd_spi);

	gpio_free(synaptics_ts_devctl_esd_regulator_info_p->tp_spi_mosi);
	gpio_free(synaptics_ts_devctl_esd_regulator_info_p->tp_spi_miso);
	gpio_free(synaptics_ts_devctl_esd_regulator_info_p->tp_spi_cs_n);
	gpio_free(synaptics_ts_devctl_esd_regulator_info_p->tp_spi_clk);
}

void synaptics_ts_esd_regulator_remove(void)
{
	int ret;

	gpio_request(synaptics_ts_devctl_esd_regulator_info_p->tp_pwr_en, "TP_PWR_EN");
	gpio_set_value(synaptics_ts_devctl_esd_regulator_info_p->tp_pwr_en, 0);
	gpio_free(synaptics_ts_devctl_esd_regulator_info_p->tp_pwr_en);

	if(synaptics_ts_esd_vddh != NULL){
		ret = regulator_disable(synaptics_ts_esd_vddh);
		if (ret){
			SYNAPTICS_TS_LOG_ERR_PRINT("regulator_disable vddh Err[%d]",ret);
		}

		regulator_put(synaptics_ts_esd_vddh);
		synaptics_ts_esd_vddh = NULL;
	}
}
/* ===========================================================================*/
/* ===========================================================================*/
/* ===========================================================================*/
/* -------------------------------------------------------------------------- */
#define SYNAPTICS_TS_READ_SERIAL_WAIT_US		10
#define SYNAPTICS_TS_SERIAL_NUMBER_ALL_SIZE	0x58

/* -------------------------------------------------------------------------- */
/* -------------------------------------------------------------------------- */
static struct rmi_map* synaptics_ts_fwctl_ic_init(struct synaptics_ts_rmi_spi *ts)
{
	return kzalloc(sizeof(struct rmi_map), GFP_KERNEL);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_loader_init_writeconfig(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	u8 data[2];

	data[0] = 0;
	data[1] = 0;
	return M_WRITE_PACKET_FUNC(fc_p, fc_p->map_p->fn34.dataBase, data, 2);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_loader_get_config_blocknum(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	return F34_QUERY_CONFIGBLOCKCOUNT(fc_p->map_p->fn34.query.data);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_loader_get_firm_blocknum(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	return F34_QUERY_FIRMBLOCKCOUNT(fc_p->map_p->fn34.query.data);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_loader_get_blocksize(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	return F34_QUERY_BLOCKSIZE(fc_p->map_p->fn34.query.data);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_loader_get_result_writeconfig(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc;
	u8 status;

	rc = M_READ_FUNC(fc_p, fc_p->map_p->fn34.dataBase + 3, &status, 1);

	if(rc || (status != 0x80)){
		return -1;
	}
	return 0;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_loader_get_result_writeimage(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc;
	u8 status;

	rc = M_READ_FUNC(fc_p, fc_p->map_p->fn34.dataBase + 3, &status, 1);

	if(rc || (status != 0x80)){
		return -1;
	}
	return 0;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_loader_get_result_erase(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc;
	u8 status;

	rc = M_READ_FUNC(fc_p, fc_p->map_p->fn34.dataBase + 3, &status, 1);

	if(rc || (status != 0x80)){
		return -1;
	}
	return 0;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_loader_write_config(struct synaptics_ts_rmi_spi *ts, u8 *fwdata_p, int blockSize)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	return M_FIRMWARE_WRITE_FUNC(fc_p, fc_p->map_p->fn34.dataBase + 1, fwdata_p, blockSize);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_loader_write_image(struct synaptics_ts_rmi_spi *ts, u8 *fwdata_p, int blockSize)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	return M_FIRMWARE_WRITE_FUNC(fc_p, fc_p->map_p->fn34.dataBase + 1, fwdata_p, blockSize);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_loader_cmd(struct synaptics_ts_rmi_spi *ts, u8 cmd, u8 isLockdown)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc;
	u8  data[2];
	u8  buf;

	if(isLockdown){
		data[0] = F34_QUERY_BOOTLOADERID0(fc_p->map_p->fn34.query.data);
		data[1] = F34_QUERY_BOOTLOADERID1(fc_p->map_p->fn34.query.data);
		rc = M_WRITE_PACKET_FUNC(fc_p, fc_p->map_p->fn34.dataBase + 1, data, 2);
		if(rc){
			goto err_exit;
		}
	}

	rc = M_READ_FUNC(fc_p, fc_p->map_p->fn34.dataBase + 2, &buf, 1);
	if(rc){
		goto err_exit;
	}

	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn34.dataBase + 2, (buf & 0xC0) | (cmd & 0x3F));
	if(rc){
		goto err_exit;
	}

	return 0;

err_exit:
	return rc;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_loader_cmd_erase(struct synaptics_ts_rmi_spi *ts)
{
	int rc;

	rc = synaptics_ts_fwctl_loader_cmd(ts, 0x03, 1);
	msleep(SYNAPTICS_TS_FLASH_ERASE_WAIT_MS);
	return rc;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_loader_cmd_writeimage(struct synaptics_ts_rmi_spi *ts)
{
	return synaptics_ts_fwctl_loader_cmd(ts, 0x02, 0);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_loader_cmd_writeconfig(struct synaptics_ts_rmi_spi *ts)
{
	return synaptics_ts_fwctl_loader_cmd(ts, 0x06, 0);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_loader_cmd_enterbl(struct synaptics_ts_rmi_spi *ts)
{
	return synaptics_ts_fwctl_loader_cmd(ts, 0x0F, 1);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_loader_exit(struct synaptics_ts_rmi_spi *ts)
{
	int rc;
	u8 status = 0;

	rc = synaptics_ts_fwctl_soft_reset(ts);
	if(rc == 0)	msleep(SYNAPTICS_TS_RESET_BOOTLOADER_WAIT_MS);
	if(rc == 0)	rc = synaptics_ts_fwctl_get_device_status(ts, &status);

	if( (rc == 0) && (
		((status & 0x40) != 0) ||
		((status & 0x0F) == 4) ||
		((status & 0x0F) == 5) ||
		((status & 0x0F) == 6)) ){
		rc = (-1);
	}
	return rc;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_device_status(struct synaptics_ts_rmi_spi *ts, u8 *status_p)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	return M_READ_FUNC(fc_p, fc_p->map_p->fn01.dataBase, status_p, 1);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_soft_reset(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	return M_WRITE_FUNC(fc_p, fc_p->map_p->fn01.commandBase, 0x01);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_irqclear_get_irqfactor(struct synaptics_ts_rmi_spi *ts, u8 *status_p)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc;
	u8 buf[2]={0,0};

	rc = M_READ_FUNC(fc_p, fc_p->map_p->fn01.dataBase, buf, 2);
	if(rc == 0){
		*status_p = buf[1];
	}
	return rc;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_rezero(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_fwctl_command_force_cal(ts);
	synaptics_ts_fwctl_f54_command_completion_wait(ts, SYNAPTICS_TS_F54_COMMAND_WAIT_POLL_COUNT, SYNAPTICS_TS_F54_COMMAND_WAIT_POLL_INTERVAL);

	return 0;	// no error check
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_map_construct(struct synaptics_ts_rmi_spi *ts, int func_check)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	struct rmi_pdt	pdt;
	int				i;
	int				rc;
	int				page;
	u8				maxFinger[2];
	u8				maxPosition[4];
	char			productID[11];

	msleep(3);
	memset(fc_p->map_p, 0, sizeof(struct rmi_map));

	/* Read the PDT */
	for(page = 0; page <= SYNAPTICS_TS_PDT_PAGE_SIZE_MAX; page++){
		rc = M_WRITE_FUNC(fc_p, 0xFF, page);
		if(rc)	goto err_exit;
		for(i = 0xE9;i > 0x0a;i-=sizeof(pdt)){
			rc = M_READ_FUNC(fc_p, ((page & 0x0f) << 8) | i, (u8*)&pdt, sizeof(pdt));
			if(rc)	goto err_exit;

			if(!pdt.functionNumber){
				/** End of PDT */
				break;
			}

			switch(pdt.functionNumber){
			case 0x01:
				fc_p->map_p->fn01.enable		= 1;
				fc_p->map_p->fn01.queryBase  = ((page & 0x0f) << 8) | pdt.queryBaseAddr;
				fc_p->map_p->fn01.ctrlBase   = ((page & 0x0f) << 8) | pdt.controlBaseAddr;
				fc_p->map_p->fn01.dataBase   = ((page & 0x0f) << 8) | pdt.dataBaseAddr;
				fc_p->map_p->fn01.commandBase= ((page & 0x0f) << 8) | pdt.commandBaseAddr;

				rc = M_READ_FUNC(fc_p, fc_p->map_p->fn01.queryBase,
									fc_p->map_p->fn01.query.data, sizeof(fc_p->map_p->fn01.query.data));
				if(rc)	goto err_exit;

				memcpy(productID, &F01_QUERY_PRODUCTID(fc_p->map_p->fn01.query.data), sizeof(productID));
				productID[10] = '\0';
				break;

			case 0x05:
				fc_p->map_p->fn05.enable		= 1;
				fc_p->map_p->fn05.queryBase  = ((page & 0x0f) << 8) | pdt.queryBaseAddr;
				fc_p->map_p->fn05.ctrlBase   = ((page & 0x0f) << 8) | pdt.controlBaseAddr;
				fc_p->map_p->fn05.dataBase   = ((page & 0x0f) << 8) | pdt.dataBaseAddr;
				fc_p->map_p->fn05.commandBase= ((page & 0x0f) << 8) | pdt.commandBaseAddr;

				rc = M_READ_FUNC(fc_p, fc_p->map_p->fn05.queryBase,
									fc_p->map_p->fn05.query.data, sizeof(fc_p->map_p->fn05.query.data));
				if(rc)	goto err_exit;

				break;

			case 0x11:
				fc_p->map_p->fn11.enable		= 1;
				fc_p->map_p->fn11.queryBase  = ((page & 0x0f) << 8) | pdt.queryBaseAddr;
				fc_p->map_p->fn11.ctrlBase   = ((page & 0x0f) << 8) | pdt.controlBaseAddr;
				fc_p->map_p->fn11.dataBase   = ((page & 0x0f) << 8) | pdt.dataBaseAddr;
				fc_p->map_p->fn11.commandBase= ((page & 0x0f) << 8) | pdt.commandBaseAddr;

				rc = M_READ_FUNC(fc_p, fc_p->map_p->fn11.queryBase,
									fc_p->map_p->fn11.query.data, sizeof(fc_p->map_p->fn11.query.data));
				if(rc)	goto err_exit;

				rc = M_READ_FUNC(fc_p, fc_p->map_p->fn11.ctrlBase + 0x06, maxPosition, 4);
				if(rc)	goto err_exit;

				fc_p->map_p->fn11.ctrl.maxXPosition = maxPosition[0] | ((maxPosition[1] & 0x0F) << 0x08);
				fc_p->map_p->fn11.ctrl.maxYPosition = maxPosition[2] | ((maxPosition[3] & 0x0F) << 0x08);

				break;

			case 0x12:
				fc_p->map_p->fn12.enable		= 1;
				fc_p->map_p->fn12.queryBase  = ((page & 0x0f) << 8) | pdt.queryBaseAddr;
				fc_p->map_p->fn12.ctrlBase   = ((page & 0x0f) << 8) | pdt.controlBaseAddr;
				fc_p->map_p->fn12.dataBase   = ((page & 0x0f) << 8) | pdt.dataBaseAddr;
				fc_p->map_p->fn12.commandBase= ((page & 0x0f) << 8) | pdt.commandBaseAddr;

				{
					int j, k;
					u8 presence_size;
					u8 subpacket[0xFF];
					u16 base_addr;
					u8 reg_type_num;

					for(j = 0; j < sizeof(fc_p->map_p->fn12.query.data); j++){
						rc = M_READ_FUNC(fc_p, fc_p->map_p->fn12.queryBase + j, &fc_p->map_p->fn12.query.data[j], 1);
						DEVICE_ERR_CHECK(rc, err_exit);
					}

					presence_size = 0x00;
					memset(subpacket, 0, sizeof(subpacket));
					reg_type_num = (sizeof(fc_p->map_p->fn12.ctrl.num) / sizeof(fc_p->map_p->fn12.ctrl.num[0]));
					base_addr = fc_p->map_p->fn12.ctrlBase;

					rc = M_READ_FUNC(fc_p, fc_p->map_p->fn12.queryBase + 4, &presence_size, 1);
					DEVICE_ERR_CHECK(rc, err_exit);
					rc = M_READ_FUNC(fc_p, fc_p->map_p->fn12.queryBase + 5, subpacket, presence_size);
					DEVICE_ERR_CHECK(rc, err_exit);

					if(presence_size != 0){
						presence_size--;
					}

					for(j = 0; j < presence_size; j++){
						for(k = 0; k < 8; k++){
							if( ((j * 8) + k) < reg_type_num){
								if( (subpacket[j + 1] & (1 << k)) != 0){
									fc_p->map_p->fn12.ctrl.num[(j * 8) + k].enable = 1;
									fc_p->map_p->fn12.ctrl.num[(j * 8) + k].addr = base_addr;
									base_addr++;
								}else{
									fc_p->map_p->fn12.ctrl.num[(j * 8) + k].enable = 0;
									fc_p->map_p->fn12.ctrl.num[(j * 8) + k].addr = 0x00;
								}
							}
						}
					}

					{
						u8 buff_num = 0;
						presence_size = subpacket[0];
						rc = M_READ_FUNC(fc_p, fc_p->map_p->fn12.queryBase + 6, subpacket, presence_size);
						DEVICE_ERR_CHECK(rc, err_exit);

						for(j = 0; j < reg_type_num; j++)
						{
							u8 sub_num = 0;

							if(fc_p->map_p->fn12.ctrl.num[j].enable != 0){
								fc_p->map_p->fn12.ctrl.num[j].sub_size = subpacket[buff_num];
								buff_num++;

								for(k = 0; k < 7; k++){
									fc_p->map_p->fn12.ctrl.num[j].sub_enable[sub_num] = ((subpacket[buff_num] >> k) & 0x01);
									sub_num++;
								}
								while(buff_num < presence_size){
									if((subpacket[buff_num] & 0x80) == 0){
										buff_num++;
										break;
									}
									else{
										buff_num++;
										for(k = 0; k < 7; k++){
											fc_p->map_p->fn12.ctrl.num[j].sub_enable[sub_num] = ((subpacket[buff_num] >> k) & 0x01);
											sub_num++;
										}
									}
								}
							}
						}
					}

					/* ----- */
					presence_size = 0x00;
					memset(subpacket, 0, sizeof(subpacket));
					reg_type_num = (sizeof(fc_p->map_p->fn12.data.num) / sizeof(fc_p->map_p->fn12.data.num[0]));
					base_addr = fc_p->map_p->fn12.dataBase;

					rc = M_READ_FUNC(fc_p, fc_p->map_p->fn12.queryBase + 7, &presence_size, 1);
					DEVICE_ERR_CHECK(rc, err_exit);
					rc = M_READ_FUNC(fc_p, fc_p->map_p->fn12.queryBase + 8, subpacket, presence_size);
					DEVICE_ERR_CHECK(rc, err_exit);

					if(presence_size != 0){
						presence_size--;
					}

					for(j = 0; j < presence_size; j++){
						for(k = 0; k < 8; k++){
							if( ((j * 8) + k) < reg_type_num){
								if( (subpacket[j + 1] & (1 << k)) != 0){
									fc_p->map_p->fn12.data.num[(j * 8) + k].enable = 1;
									fc_p->map_p->fn12.data.num[(j * 8) + k].addr = base_addr;
									base_addr++;
								}else{
									fc_p->map_p->fn12.data.num[(j * 8) + k].enable = 0;
									fc_p->map_p->fn12.data.num[(j * 8) + k].addr = 0x00;
								}
							}
						}
					}

					{
						u8 buff_num = 0;
						presence_size = subpacket[0];
						rc = M_READ_FUNC(fc_p, fc_p->map_p->fn12.queryBase + 9, subpacket, presence_size);
						DEVICE_ERR_CHECK(rc, err_exit);

						for(j = 0; j < reg_type_num; j++)
						{
							u8 sub_num = 0;

							if(fc_p->map_p->fn12.data.num[j].enable != 0){
								fc_p->map_p->fn12.data.num[j].sub_size = subpacket[buff_num];
								buff_num++;

								for(k = 0; k < 7; k++){
									fc_p->map_p->fn12.data.num[j].sub_enable[sub_num] = ((subpacket[buff_num] >> k) & 0x01);
									sub_num++;
								}
								while(buff_num < presence_size){
									if((subpacket[buff_num] & 0x80) == 0){
										buff_num++;
										break;
									}
									else{
										buff_num++;
										for(k = 0; k < 7; k++){
											fc_p->map_p->fn12.data.num[j].sub_enable[sub_num] = ((subpacket[buff_num] >> k) & 0x01);
											sub_num++;
										}
									}
								}
							}
						}
					}

					rc = M_READ_PACKET_FUNC(fc_p, fc_p->map_p->fn12.ctrl.num[8].addr, maxPosition, 4);
					DEVICE_ERR_CHECK(rc, err_exit);

					fc_p->map_p->fn12.ctrl.maxXPosition = maxPosition[0] | ((maxPosition[1] & 0x0F) << 0x08);
					fc_p->map_p->fn12.ctrl.maxYPosition = maxPosition[2] | ((maxPosition[3] & 0x0F) << 0x08);

					rc = M_READ_PACKET_FUNC(fc_p, fc_p->map_p->fn12.ctrl.num[23].addr, maxFinger, 2);
					DEVICE_ERR_CHECK(rc, err_exit);

					fc_p->map_p->fn12.ctrl.maxFingerNum = maxFinger[1];

					fc_p->map_p->fn12.ctrl.support_object_glove = ((F12_QUERY_SUPPORTEDOBJECTTYPES(fc_p->map_p->fn12.query.data) >> 5) & 0x01);
				}

				break;

			case 0x34:
				fc_p->map_p->fn34.enable		= 1;
				fc_p->map_p->fn34.queryBase = ((page & 0x0f) << 8) | pdt.queryBaseAddr;
				fc_p->map_p->fn34.dataBase  = ((page & 0x0f) << 8) | pdt.dataBaseAddr;
				fc_p->map_p->fn34.ctrlBase   = ((page & 0x0f) << 8) | pdt.controlBaseAddr;

				rc = M_READ_PACKET_FUNC(fc_p, fc_p->map_p->fn34.queryBase,
									fc_p->map_p->fn34.query.data, sizeof(fc_p->map_p->fn34.query.data));
				if(rc)	goto err_exit;

				break;

			case 0x54:
				fc_p->map_p->fn54.enable		= 1;
				fc_p->map_p->fn54.queryBase  = ((page & 0x0f) << 8) | pdt.queryBaseAddr;
				fc_p->map_p->fn54.ctrlBase   = ((page & 0x0f) << 8) | pdt.controlBaseAddr;
				fc_p->map_p->fn54.dataBase   = ((page & 0x0f) << 8) | pdt.dataBaseAddr;
				fc_p->map_p->fn54.commandBase= ((page & 0x0f) << 8) | pdt.commandBaseAddr;

				rc = M_READ_FUNC(fc_p, fc_p->map_p->fn54.queryBase,
									fc_p->map_p->fn54.query.data, sizeof(fc_p->map_p->fn54.query.data));
				if(rc)	goto err_exit;

				break;

			case 0x19:
				fc_p->map_p->fn19.enable		= 1;
				fc_p->map_p->fn19.queryBase  = ((page & 0x0f) << 8) | pdt.queryBaseAddr;
				fc_p->map_p->fn19.ctrlBase   = ((page & 0x0f) << 8) | pdt.controlBaseAddr;
				fc_p->map_p->fn19.dataBase   = ((page & 0x0f) << 8) | pdt.dataBaseAddr;
				fc_p->map_p->fn19.commandBase= ((page & 0x0f) << 8) | pdt.commandBaseAddr;

				rc = M_READ_FUNC(fc_p, fc_p->map_p->fn19.queryBase,
									fc_p->map_p->fn19.query.data, sizeof(fc_p->map_p->fn19.query.data));
				if(rc)	goto err_exit;

				break;

			case 0x1A:
				fc_p->map_p->fn1A.enable		= 1;
				fc_p->map_p->fn1A.queryBase  = ((page & 0x0f) << 8) | pdt.queryBaseAddr;
				fc_p->map_p->fn1A.ctrlBase   = ((page & 0x0f) << 8) | pdt.controlBaseAddr;
				fc_p->map_p->fn1A.dataBase   = ((page & 0x0f) << 8) | pdt.dataBaseAddr;
				fc_p->map_p->fn1A.commandBase= ((page & 0x0f) << 8) | pdt.commandBaseAddr;

				rc = M_READ_FUNC(fc_p, fc_p->map_p->fn1A.queryBase,
									fc_p->map_p->fn1A.query.data, sizeof(fc_p->map_p->fn1A.query.data));
				if(rc)	goto err_exit;

				break;

			case 0x51:
				fc_p->map_p->fn51.enable		= 1;
				fc_p->map_p->fn51.queryBase  = ((page & 0x0f) << 8) | pdt.queryBaseAddr;
				fc_p->map_p->fn51.ctrlBase   = ((page & 0x0f) << 8) | pdt.controlBaseAddr;
				fc_p->map_p->fn51.dataBase   = ((page & 0x0f) << 8) | pdt.dataBaseAddr;
				fc_p->map_p->fn51.commandBase= ((page & 0x0f) << 8) | pdt.commandBaseAddr;

				rc = M_READ_FUNC(fc_p, fc_p->map_p->fn51.queryBase,
									fc_p->map_p->fn51.query.data, sizeof(fc_p->map_p->fn51.query.data));
				if(rc)	goto err_exit;

				break;

			default:
				break;
			}
		}
	}
	rc = M_WRITE_FUNC(fc_p, 0xFF, 0x00);
	if(rc)	goto err_exit;

	if(0 == fc_p->map_p->fn01.enable){
		SYNAPTICS_TS_LOG_ERR_PRINT("map construct error. fn01=disable\n");
		rc = -1;
		goto err_exit;
	}

	if(func_check){
		u8 buf;
		rc = synaptics_ts_fwctl_get_device_status(ts, &buf);
		if(rc)	goto err_exit;
		if((buf & 0x0F) == 4 || (buf & 0x0F) == 5 || (buf & 0x0F) == 6){
			if(	fc_p->map_p->fn34.enable == 0){
				rc = -1;
				SYNAPTICS_TS_LOG_ERR_PRINT("map construct error. fw status = 0x%02X / fn34=disable\n", buf);
				goto err_exit;
			}
		}else{
			if(	fc_p->map_p->fn12.enable == 0 ||
				fc_p->map_p->fn54.enable == 0)
			{
				rc = -1;
				SYNAPTICS_TS_LOG_ERR_PRINT("map construct error. fw status = 0x%02X / fn12=%s, fn54=%s\n",
					buf,
					(fc_p->map_p->fn12.enable == 1)? "enable" : "disable",
					(fc_p->map_p->fn54.enable == 1)? "enable" : "disable");
				goto err_exit;
			}
		}
	}

	if(rc == 0){
		rc = M_READ_PACKET_FUNC(fc_p,
					fc_p->map_p->fn12.ctrl.num[11].addr,
					fc_p->map_p->reg_F12_CTRL11_val,
					sizeof(fc_p->map_p->reg_F12_CTRL11_val));
	}

	if(rc == 0){
		rc = M_READ_PACKET_FUNC(fc_p,
					fc_p->map_p->fn12.ctrl.num[23].addr,
					&fc_p->map_p->reg_F12_CTRL23_object_report_enable,
					1);
	}

err_exit:
	return rc;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_set_doze(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc;
	u8 val;
	rc = M_READ_FUNC(fc_p, fc_p->map_p->fn01.ctrlBase, &val, 1);
	if(rc == 0){
		val &= (~0x04);
		rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn01.ctrlBase, val);
		if(rc == 0)	synaptics_ts_fwctl_set_dev_state(ts, SYNAPTICS_TS_DEV_STATE_DOZE);
	}
	return rc;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_set_active(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc;
	u8 val;
	rc = M_READ_FUNC(fc_p, fc_p->map_p->fn01.ctrlBase, &val, 1);
	if(rc == 0){
		val |= 0x04;
		rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn01.ctrlBase, val);
		if(rc == 0)	synaptics_ts_fwctl_set_dev_state(ts, SYNAPTICS_TS_DEV_STATE_ACTIVE);
	}
	return rc;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_set_sleepmode_on(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc;
	u8 val;
	rc = M_READ_FUNC(fc_p, fc_p->map_p->fn01.ctrlBase, &val, 1);
	if(rc == 0){
		val = (val & (~0x03)) | 0x01;	/* 0xfc | 0x01 */
		rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn01.ctrlBase, val);
		if(rc == 0)	synaptics_ts_fwctl_set_dev_state(ts, SYNAPTICS_TS_DEV_STATE_SLEEP);
	}
	return rc;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_set_sleepmode_off(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc;
	u8 val;
	rc = M_READ_FUNC(fc_p, fc_p->map_p->fn01.ctrlBase, &val, 1);
	if(rc == 0){
		val &= (~0x03);	/* 0xfc */
		rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn01.ctrlBase, val);
	}
	return rc;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_fingermax(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	if(fc_p->map_p->fn12.ctrl.maxFingerNum > SYNAPTICS_TS_FINGER_MAX){
		return SYNAPTICS_TS_FINGER_MAX;
	}
	return fc_p->map_p->fn12.ctrl.maxFingerNum;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_fingerinfo(struct synaptics_ts_rmi_spi *ts, u8 *buf_p, int read_cnt, u8 *irqsts_p, u8 *extsts_p, u8 **finger_pp)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	u32 read_finger_info_size;
	int fingerMax = synaptics_ts_fwctl_get_fingermax(ts);

	if(fingerMax < SYNAPTICS_TS_FINGER_MAX){
		read_finger_info_size = (fingerMax * 8);
	}else{
		read_finger_info_size = (SYNAPTICS_TS_FINGER_MAX * 8);
	}

	M_READ_PACKET_FUNC(fc_p, fc_p->map_p->fn01.dataBase, buf_p, 2);

	{
		u8 object_attention = 0;
		int i;

		read_finger_info_size = 0;
		M_READ_PACKET_FUNC(fc_p, fc_p->map_p->fn12.data.num[15].addr, &object_attention, 1);
		for(i = 0; i < SYNAPTICS_TS_FINGER_MAX; i++){
			if( ((object_attention >> i) & 0x01) != 0 ){
				read_finger_info_size = ((i + 1) * 8);
			}
		}
	}
	M_READ_PACKET_FUNC(fc_p, fc_p->map_p->fn12.data.num[1].addr, &buf_p[2], read_finger_info_size);

	*irqsts_p = buf_p[1];
	*finger_pp = &buf_p[2];
	*extsts_p = 0;

	return 0;	// no error check
}

/* -------------------------------------------------------------------------- */
static u8* synaptics_ts_fwctl_get_finger_info_buf(struct synaptics_ts_rmi_spi *ts, int fingerid, int fingerMax, u8 *buf_p)
{
	return &buf_p[fingerid * 8];
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_finger_state(struct synaptics_ts_rmi_spi *ts, int fingerid, int fingerMax, u8 *buf_p)
{
	u8 *d_p;
	d_p = synaptics_ts_fwctl_get_finger_info_buf(ts, fingerid, fingerMax, buf_p);
	return F12_DATA_FINGERSTATE( d_p );
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_finger_pos_x(struct synaptics_ts_rmi_spi *ts, u8 *buf_p)
{
	return F12_DATA_XPOS(buf_p);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_finger_pos_y(struct synaptics_ts_rmi_spi *ts, u8 *buf_p)
{
	return F12_DATA_YPOS(buf_p);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_finger_wx(struct synaptics_ts_rmi_spi *ts, u8 *buf_p)
{
	return F12_DATA_WX(buf_p);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_finger_wy(struct synaptics_ts_rmi_spi *ts, u8 *buf_p)
{
	return F12_DATA_WY(buf_p);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_finger_z(struct synaptics_ts_rmi_spi *ts, u8 *buf_p)
{
	return F12_DATA_Z(buf_p);
}

/* -------------------------------------------------------------------------- */
static void synaptics_ts_fwctl_get_gesture(struct synaptics_ts_rmi_spi *ts, int fingerMax, u8 *buf_p, u8 *gs1_p, u8 *gs2_p)
{
	*gs1_p = 0;
	*gs2_p = 0;
}

/* -------------------------------------------------------------------------- */
static char* synaptics_ts_fwctl_strstr(u8 *data_p, int data_length, u8 *search_p, int search_length)
{
	int i, j;

	for(i = 0; i < data_length; i++){
		if(data_p[i] == search_p[0]){
			for(j = 0; j < search_length; j++){
				if(data_p[i+j] != search_p[j]){
					break;
				}
			}
			if(j == search_length){
				// search success
				return &data_p[i];
			}
		}
	}
	// search fail
	return NULL;
}

static int synaptics_ts_fwctl_make_serial_number_data(u8 *data_p, int data_length, u8 *buf_p)
{
	struct read_info_s {
		char	*search_str;
		int		read_length;
	};
	struct read_info_s read_info[] = {
		{"Year:",	2},
		{"Mth:",	2},
		{"Day:",	2},
		{NULL,		1},
		{"SN:",		9},
	};

	int i;
	char *str_p;
	char tmp_str[30];

	buf_p[0] = '\0';

	for(i = 0; i < (sizeof(read_info) / sizeof(struct read_info_s)); i++){
		if(sizeof(tmp_str) < read_info[i].read_length + 1){
			SYNAPTICS_TS_LOG_ERR_PRINT("%s(): read buffer over error\n", __func__);
			return -1;
		}

		if(read_info[i].search_str != NULL){
			str_p = synaptics_ts_fwctl_strstr(data_p, data_length, read_info[i].search_str, strlen(read_info[i].search_str));
			if(str_p == NULL){
				SYNAPTICS_TS_LOG_ERR_PRINT("%s(): serial number tag \"%s\" not found.\n", __func__, read_info[i].search_str);
				return -1;
			}
			// skip search str and 1byte blank
			str_p += strlen(read_info[i].search_str) + 1;
			strncpy(tmp_str, str_p, read_info[i].read_length);
			tmp_str[read_info[i].read_length] = '\0';
		}
		else{
			// fill with '0'
			memset(tmp_str, '0', read_info[i].read_length);
			tmp_str[read_info[i].read_length] = '\0';
		}

		strcat(buf_p, tmp_str);
	}
	return 0;
}

static int synaptics_ts_fwctl_get_serial_number(struct synaptics_ts_rmi_spi *ts, u8 *buf_p)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc;
	u8 blockNum[2];
	u16 blockNumber;
	u8 buf;
	int retrycnt;
	int blockSize;
	u8 serial_all[SYNAPTICS_TS_SERIAL_NUMBER_ALL_SIZE+1] = {0};
	u8 serial_data[SYNAPTICS_TS_SERIAL_NUMBER_ALL_SIZE+1] = {0};
	int i;
	int loopcnt;
	int readsize;

	if(fc_p->map_p->fn34.enable != 1){
		rc = -1;
		goto err_exit;
	}

	blockSize = F34_QUERY_BLOCKSIZE(fc_p->map_p->fn34.query.data);

	loopcnt = ((SYNAPTICS_TS_SERIAL_NUMBER_ALL_SIZE - 1) / blockSize) + 1;
	for(i = 0; i < loopcnt; i++){
		blockNumber = i;

		// write F34_BlockNumber and ConfigurationAreaSelect(0x01)
		blockNum[0] = blockNumber & 0xff;
		blockNum[1] = (blockNumber >> 8) & 0x1f;
		blockNum[1] |= (0x01 << 5);
		rc = M_WRITE_PACKET_FUNC(fc_p, fc_p->map_p->fn34.dataBase, blockNum, 2);
		if(rc){
			rc = -2;
			goto err_exit;
		}

		// write FlashCommand : Read Configuration Block(0x05)
		rc = M_READ_FUNC(fc_p, fc_p->map_p->fn34.dataBase + 2, &buf, 1);
		if(rc){
			rc = -3;
			goto err_exit;
		}

		rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn34.dataBase + 2, (buf & 0xC0) | (0x05 & 0x3F));
		if(rc){
			rc = -4;
			goto err_exit;
		}

		// wait for flash ready
		retrycnt = 500;
		while(retrycnt){
			rc = M_READ_FUNC(fc_p, fc_p->map_p->fn34.dataBase + 3, &buf, 1);
			if(rc){
				rc = -5;
				goto err_exit;
			}
			if(buf == 0x02){
				break;
			}
			udelay(SYNAPTICS_TS_READ_SERIAL_WAIT_US);
			retrycnt--;
		}
		if(retrycnt == 0){
			rc = -6;
			goto err_exit;
		}

		// read block data
		if(i == (loopcnt - 1)){
			readsize = SYNAPTICS_TS_SERIAL_NUMBER_ALL_SIZE % blockSize;
		}
		else{
			readsize = blockSize;
		}
		rc = M_READ_PACKET_FUNC(fc_p, fc_p->map_p->fn34.dataBase + 1, &serial_all[blockSize * i], readsize);
		if(rc){
			rc = -7;
			goto err_exit;
		}
	}

	// make serialnumber strings
	rc = synaptics_ts_fwctl_make_serial_number_data(serial_all, SYNAPTICS_TS_SERIAL_NUMBER_ALL_SIZE, serial_data);
	if(rc){
		rc = -8;
		goto err_exit;
	}

	memcpy(buf_p, serial_data, SYNAPTICS_TS_READ_SERIAL_NUMBER_SIZE);

	return 0;

err_exit:
	#if defined(SYNAPTICS_TS_READ_SERIAL_NUMBER_CHECK_F01_ENABLE)
	{
		u8 addr;
		u8 sprintfbuf[10];

		rc = M_READ_FUNC(fc_p, 0xe3, &addr, 1);
		if(rc == 0){
			rc = M_READ_FUNC(fc_p, addr + 4, serial_data, SYNAPTICS_TS_READ_SERIAL_NUMBER_FROM_F01_SIZE);
			if(rc == 0){
				for(i = 0; i < SYNAPTICS_TS_READ_SERIAL_NUMBER_FROM_F01_SIZE; i++){
					sprintf(sprintfbuf, "%x%x", ((serial_data[i] >> 4) & 0x0f), (serial_data[i] & 0x0f));
					buf_p[i*2  ] = sprintfbuf[0];
					buf_p[i*2+1] = sprintfbuf[1];
				}
			}
		}

		return rc;
	}
	#endif /* SYNAPTICS_TS_READ_SERIAL_NUMBER_CHECK_F01_ENABLE */
	SYNAPTICS_TS_LOG_ERR_PRINT("%s(): error ret=%d\n", __func__, rc);
	return rc;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_fwver(struct synaptics_ts_rmi_spi *ts, u16 *ver_p)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc=0;
	u8 buf[2] = { 0x00, 0x00 };

	*ver_p = 0;
	rc = M_READ_FUNC(fc_p, fc_p->map_p->fn34.ctrlBase + 2, buf, 2);
	if(rc == 0){
		if((buf[0] != 0x00) || (buf[1] != 0x00)){
			*ver_p = ((buf[0] << 0x08) & 0xff00) | buf[1];
		}else{
			rc = (-1);
		}
	}
	return rc;

}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_tm_mode(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int tm_mode;
	if(fc_p->map_p->fn05.enable != 0){
		tm_mode = SYNAPTICS_TS_FWTESTMODE_V02;
	}else{
		tm_mode = SYNAPTICS_TS_FWTESTMODE_V03;
	}
	return tm_mode;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_tm_rxsize(struct synaptics_ts_rmi_spi *ts)
{
	return SYNAPTICS_TS_TM_TXNUM_MAX;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_tm_txsize(struct synaptics_ts_rmi_spi *ts)
{
	return SYNAPTICS_TS_TM_RXNUM_MAX;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_tm_frameline(struct synaptics_ts_rmi_spi *ts, u8 tm_mode, u8 *tm_data_p)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int i, j;
	u8  tmp[SYNAPTICS_TS_TM_TXNUM_MAX * 2];
	int index = 0;
	int receive_num = synaptics_ts_fwctl_get_tm_rxsize(ts);
	int trans_num   = synaptics_ts_fwctl_get_tm_txsize(ts);

	memset(tmp, 0, sizeof(tmp));

	for(i = 0;i < trans_num;i++){
		M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase + 1, (index & 0xFF));
		M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase + 2, ((index >> 0x08) & 0xFF));

		M_READ_FUNC(fc_p, fc_p->map_p->fn54.dataBase + 3, tmp, receive_num * 2);
		index += (receive_num * 2);

		for(j = 0;j < receive_num;j++){
			tm_data_p[(j * trans_num * 2) + (i * 2)]     = tmp[j * 2];
			tm_data_p[(j * trans_num * 2) + (i * 2) + 1] = tmp[(j * 2) + 1];
		}
	}

	return 0;	// no error check
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_tm_baseline(struct synaptics_ts_rmi_spi *ts, u8 tm_mode, u8 *tm_data_p)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int i, j;
	u8  tmp[SYNAPTICS_TS_TM_TXNUM_MAX * 2];
	int index = 0;
	int receive_num = synaptics_ts_fwctl_get_tm_rxsize(ts);
	int trans_num   = synaptics_ts_fwctl_get_tm_txsize(ts);

	for(i = 0;i < trans_num;i++){
		M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase + 1, (index & 0xFF));
		M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase + 2, ((index >> 0x08) & 0xFF));

		M_READ_FUNC(fc_p, fc_p->map_p->fn54.dataBase + 3, tmp, receive_num * 2);
		index += (receive_num * 2);
			
		for(j = 0;j < receive_num;j++){
			tm_data_p[(j * trans_num * 2) + (i * 2)]     = tmp[j * 2];
			tm_data_p[(j * trans_num * 2) + (i * 2) + 1] = tmp[(j * 2) + 1];
		}
	}
	
	return 0;	// no error check
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_tm_baseline_raw(struct synaptics_ts_rmi_spi *ts, u8 tm_mode, u8 *tm_data_p)
{
	return synaptics_ts_fwctl_get_tm_baseline(ts, tm_mode, tm_data_p);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_tm_hybrid_adc(struct synaptics_ts_rmi_spi *ts, u8 tm_mode, u8 *tm_data_p)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int i;
	u8  tmp[SYNAPTICS_TS_TM_TXNUM_MAX * 4];
	int index = 0;
	int receive_num = synaptics_ts_fwctl_get_tm_rxsize(ts);
	int trans_num   = synaptics_ts_fwctl_get_tm_txsize(ts);

	M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase + 1, (index & 0xFF));
	M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase + 2, ((index >> 0x08) & 0xFF));

	M_READ_PACKET_FUNC(fc_p, fc_p->map_p->fn54.dataBase + 3, tmp, receive_num * 4);
	index += (receive_num * 4);
		
	for(i = 0;i < receive_num;i++){
		tm_data_p[(i * 4)]     = tmp[i * 4];
		tm_data_p[(i * 4) + 1] = tmp[(i * 4) + 1];
		tm_data_p[(i * 4) + 2] = tmp[(i * 4) + 2];
		tm_data_p[(i * 4) + 3] = tmp[(i * 4) + 3];
	}

	M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase + 1, (index & 0xFF));
	M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase + 2, ((index >> 0x08) & 0xFF));

	M_READ_PACKET_FUNC(fc_p, fc_p->map_p->fn54.dataBase + 3, tmp, trans_num * 4);
	index += (trans_num * 4);
		
	for(i = 0;i < trans_num;i++){
		tm_data_p[(receive_num * 4) + (i * 4)]     = tmp[i * 4];
		tm_data_p[(receive_num * 4) + (i * 4) + 1] = tmp[(i * 4) + 1];
		tm_data_p[(receive_num * 4) + (i * 4) + 2] = tmp[(i * 4) + 2];
		tm_data_p[(receive_num * 4) + (i * 4) + 3] = tmp[(i * 4) + 3];
	}

	return 0;	// no error check
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_tm_adc_range(struct synaptics_ts_rmi_spi *ts, u8 tm_mode, u8 *tm_data_p)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int i, j;
	u8  tmp[SYNAPTICS_TS_TM_TXNUM_MAX * 2];
	int index = 0;
	int receive_num = synaptics_ts_fwctl_get_tm_rxsize(ts);
	int trans_num   = synaptics_ts_fwctl_get_tm_txsize(ts);

	memset(tmp, 0, sizeof(tmp));

	for(i = 0;i < trans_num;i++){
		M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase + 1, (index & 0xFF));
		M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase + 2, ((index >> 0x08) & 0xFF));

		M_READ_FUNC(fc_p, fc_p->map_p->fn54.dataBase + 3, tmp, receive_num * 2);
		index += (receive_num * 2);
			
		for(j = 0;j < receive_num;j++){
			tm_data_p[(j * trans_num * 2) + (i * 2)]     = tmp[j * 2];
			tm_data_p[(j * trans_num * 2) + (i * 2) + 1] = tmp[(j * 2) + 1];
		}
	}

	return 0;	// no error check
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_tm_moisture(struct synaptics_ts_rmi_spi *ts, u8 tm_mode, u8 *tm_data_p)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int i, j;
	u8  tmp[SYNAPTICS_TS_TM_TXNUM_MAX * 2];
	int index = 0;
	int receive_num = synaptics_ts_fwctl_get_tm_rxsize(ts);
	int trans_num   = synaptics_ts_fwctl_get_tm_txsize(ts);

	memset(tmp, 0, sizeof(tmp));

	for(i = 0;i < trans_num;i++){
		M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase + 1, (index & 0xFF));
		M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase + 2, ((index >> 0x08) & 0xFF));

		M_READ_FUNC(fc_p, fc_p->map_p->fn54.dataBase + 3, tmp, receive_num * 2);
		index += (receive_num * 2);
			
		for(j = 0;j < receive_num;j++){
			tm_data_p[(j * trans_num * 2) + (i * 2)]     = tmp[j * 2];
			tm_data_p[(j * trans_num * 2) + (i * 2) + 1] = tmp[(j * 2) + 1];
		}
	}

	return 0;	// no error check
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_tm_moisture_no_mask(struct synaptics_ts_rmi_spi *ts, u8 tm_mode, u8 *tm_data_p)
{
	return synaptics_ts_fwctl_get_tm_moisture(ts, tm_mode, tm_data_p);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_cmd_tm_frameline(struct synaptics_ts_rmi_spi *ts, u8 tm_mode)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc;
	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase, 0x02);
	if(rc == 0)	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.commandBase, 0x01);
	if(rc != 0){
	}
	return 0;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_cmd_tm_baseline(struct synaptics_ts_rmi_spi *ts, u8 tm_mode)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc;
	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase, 0x03);
	if(rc == 0)	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.commandBase, 0x01);
	if(rc != 0){
		SYNAPTICS_TS_LOG_ERR_PRINT("%s(): err %d\n", __func__, rc);
	}
	return 0;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_cmd_tm_baseline_raw(struct synaptics_ts_rmi_spi *ts, u8 tm_mode)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc;
	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.commandBase, 0x01);
	if(rc != 0){
		SYNAPTICS_TS_LOG_ERR_PRINT("%s(): err %d\n", __func__, rc);
	}
	return 0;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_cmd_tm_hybrid_adc(struct synaptics_ts_rmi_spi *ts, u8 tm_mode)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc;
	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase, 0x3B);
	if(rc == 0)	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.commandBase, 0x01);
	if(rc != 0){
		SYNAPTICS_TS_LOG_ERR_PRINT("%s(): err %d\n", __func__, rc);
	}
	return 0;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_cmd_tm_adc_range(struct synaptics_ts_rmi_spi *ts, u8 tm_mode)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc;
	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase, 0x17);
	if(rc == 0)	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.commandBase, 0x01);
	if(rc != 0){
		SYNAPTICS_TS_LOG_ERR_PRINT("%s(): err %d\n", __func__, rc);
	}
	return 0;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_cmd_tm_moisture(struct synaptics_ts_rmi_spi *ts, u8 tm_mode)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc;
	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase, 0x4C);
	if(rc == 0)	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.commandBase, 0x01);
	if(rc != 0){
		SYNAPTICS_TS_LOG_ERR_PRINT("%s(): err %d\n", __func__, rc);
	}
	return 0;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_cmd_tm_moisture_no_mask(struct synaptics_ts_rmi_spi *ts, u8 tm_mode)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc;
	int i;
	char mask_reg_data[0x10];
	char buf[3];

	if(fc_p->init_scan_param_flg == 0){
		fc_p->init_scan_param_flg = 1;

		for(i = 0; i < sizeof(mask_reg_data); i++){
			mask_reg_data[i] = 0xFF;
		}

		M_WRITE_PACKET_FUNC(fc_p, fc_p->map_p->fn12.ctrl.num[34].addr, mask_reg_data, sizeof(mask_reg_data));

		M_READ_FUNC(fc_p, fc_p->map_p->fn12.ctrl.num[33].addr, buf, sizeof(buf));
		buf[2] = 0x00;
		M_WRITE_PACKET_FUNC(fc_p, fc_p->map_p->fn12.ctrl.num[33].addr, buf, sizeof(buf));
	}

	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase, 0x4C);
	if(rc == 0)	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.commandBase, 0x01);
	if(rc != 0){
		SYNAPTICS_TS_LOG_ERR_PRINT("%s(): err %d\n", __func__, rc);
	}
	return 0;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_initparam(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc = 0;

	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn01.dataBase, 0x00);
	if(rc != 0)	goto err_exit;

	if(fc_p->map_p->fn11.enable){
		u8 data;

		rc = M_READ_FUNC(fc_p, fc_p->map_p->fn11.ctrlBase, &data, 1);
		if(rc != 0)	goto err_exit;

		rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn11.ctrlBase, (data & 0xF8) | 0x00);
		if(rc != 0)	goto err_exit;
	}

	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn01.ctrlBase + 1, SYNAPTICS_TS_IRQ_ALL);

err_exit:
	return rc;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_initparam_activemode(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc = 0;

	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn01.ctrlBase, 0x84);
	if(rc == 0){
		synaptics_ts_fwctl_set_dev_state(ts, SYNAPTICS_TS_DEV_STATE_ACTIVE);
	}
	return rc;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_start_testmode(struct synaptics_ts_rmi_spi *ts, u8 tm_mode)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc = 0;

	if(tm_mode == SYNAPTICS_TS_FWTESTMODE_V01){
		rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn01.ctrlBase, 0x04);
		if(rc != 0)	goto err_exit;
		synaptics_ts_fwctl_set_dev_state(ts, SYNAPTICS_TS_DEV_STATE_ACTIVE);

		rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn01.ctrlBase + 1, 0x00);
		if(rc != 0)	goto err_exit;

		rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn01.dataBase, 0x42);
		if(rc != 0)	goto err_exit;

		rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn01.dataBase, 0xe1);
		if(rc != 0)	goto err_exit;

		rc = M_WRITE_FUNC(fc_p, 0xff, 0x80);
		if(rc != 0)	goto err_exit;
		rc = M_WRITE_FUNC(fc_p, 0x00, 0x01);
		if(rc != 0)	goto err_exit;

	}else{
		rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn01.ctrlBase, 0x04);
		if(rc != 0)	goto err_exit;
		synaptics_ts_fwctl_set_dev_state(ts, SYNAPTICS_TS_DEV_STATE_ACTIVE);

		rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn01.ctrlBase + 1, SYNAPTICS_TS_IRQ_ANALOG);
		if(rc != 0)	goto err_exit;
		rc = M_WRITE_FUNC(fc_p, 0xff, 0x01);
		if(rc != 0)	goto err_exit;
	}
	synaptics_ts_fwctl_set_dev_state(ts, SYNAPTICS_TS_DEV_STATE_TESTMODE);

	fc_p->init_scan_param_flg = 0;

err_exit:
	return rc;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_stop_testmode(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	return M_WRITE_FUNC(fc_p, 0xff, 0x00);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_baseline_offset_disable(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	u8  buf;
	int rc=0;

	rc = M_READ_FUNC(fc_p, fc_p->map_p->fn54.ctrlBase + SYNAPTICS_TS_REG_F54_ANALOG_CTRL88_OFFSET, &buf, 1);
	if(rc != 0)	goto err_exit;

	if(SYNAPTICS_TS_BASELINE_OFFSET_CBC_READ_AFTER_WAIT > 0){
		msleep(SYNAPTICS_TS_BASELINE_OFFSET_CBC_READ_AFTER_WAIT);
	}

	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.ctrlBase + SYNAPTICS_TS_REG_F54_ANALOG_CTRL88_OFFSET, buf & ~0x20);
	if(rc != 0)	goto err_exit;
	rc = synaptics_ts_fwctl_command_force_update(ts);
	if(rc != 0)	goto err_exit;

	rc = synaptics_ts_fwctl_f54_command_completion_wait(ts, SYNAPTICS_TS_F54_COMMAND_WAIT_POLL_COUNT, SYNAPTICS_TS_F54_COMMAND_WAIT_POLL_INTERVAL);
	if(rc){
		SYNAPTICS_TS_LOG_ERR_PRINT("F54_CTRL88 update timed out\n");
		return rc;
	}

	if(SYNAPTICS_TS_BASELINE_OFFSET_CBC_SET_AFTER_WAIT > 0){
		msleep(SYNAPTICS_TS_BASELINE_OFFSET_CBC_SET_AFTER_WAIT);
	}

	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn01.ctrlBase,       0x04);
	if(rc != 0)	goto err_exit;

	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn01.ctrlBase + 1,   SYNAPTICS_TS_IRQ_ANALOG);
	if(rc != 0)	goto err_exit;

	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.dataBase,       0x14);
	if(rc != 0)	goto err_exit;

	rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.ctrlBase + SYNAPTICS_TS_REG_F54_ANALOG_CTRL41_OFFSET, 0x01);
	if(rc != 0)	goto err_exit;

	rc = synaptics_ts_fwctl_command_force_update(ts);
	if(rc != 0)	goto err_exit;

	rc = synaptics_ts_fwctl_f54_command_completion_wait(ts, SYNAPTICS_TS_F54_COMMAND_WAIT_POLL_COUNT, SYNAPTICS_TS_F54_COMMAND_WAIT_POLL_INTERVAL);
	if(rc){
		SYNAPTICS_TS_LOG_ERR_PRINT("F54_CTRL41 update timed out\n");
		return rc;
	}

	rc = synaptics_ts_fwctl_command_force_cal(ts);
	if(rc != 0)	goto err_exit;
	rc = synaptics_ts_fwctl_f54_command_completion_wait(ts, SYNAPTICS_TS_F54_COMMAND_WAIT_POLL_COUNT, SYNAPTICS_TS_F54_COMMAND_WAIT_POLL_INTERVAL);
	if(rc){
		SYNAPTICS_TS_LOG_ERR_PRINT("F54_CTRL41 update timed out\n");
		return rc;
	}

err_exit:
	return rc;
}
/* -------------------------------------------------------------------------- */
static void synaptics_ts_fwctl_set_dev_state(struct synaptics_ts_rmi_spi *ts, u8 state)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	fc_p->dev_state = state;
}

/* -------------------------------------------------------------------------- */
static u8 synaptics_ts_fwctl_get_dev_state(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	return fc_p->dev_state;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_maxXPosition(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	return fc_p->map_p->fn12.ctrl.maxXPosition;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_maxYPosition(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	return fc_p->map_p->fn12.ctrl.maxYPosition;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_AnalogCMD(struct synaptics_ts_rmi_spi *ts, u8 *buf_p)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	return M_READ_FUNC(fc_p, fc_p->map_p->fn54.commandBase, buf_p, 1);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_command_force_update(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc = 0;
	if(fc_p->map_p->fn54.enable != 0){
		rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.commandBase, 0x04);
	}
	return rc;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_command_force_cal(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc = 0;
	if(fc_p->map_p->fn54.enable != 0){
		rc = M_WRITE_FUNC(fc_p, fc_p->map_p->fn54.commandBase, 0x02);
	}
	return rc;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_f54_command_completion_wait(struct synaptics_ts_rmi_spi *ts, int max, int interval)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	u8  buf   = 0xFF;
	int count = 0;
	int ret   = 0;

	if( synaptics_ts_fwctl_get_dev_state(ts) == SYNAPTICS_TS_DEV_STATE_SLEEP ){
		return 0;
	}

	do{
		msleep(interval);
		M_READ_FUNC(fc_p, fc_p->map_p->fn54.commandBase, &buf, 1);
	}while(++count < max && buf != 0);

	if(buf != 0){
		SYNAPTICS_TS_LOG_ERR_PRINT("%s(): wait count over\n", __func__);
		ret = -1;
	}
	return ret;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_get_productid(struct synaptics_ts_rmi_spi *ts, u8 *buf_p)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	char productID[11];
	int rc = 0;

	rc = M_READ_FUNC(fc_p, fc_p->map_p->fn01.queryBase + 11, productID, sizeof(productID));
	productID[10] = '\0';
	if(rc == 0){
		strcpy(buf_p, &productID[0]);
	}

	return rc;
}

/* -------------------------------------------------------------------------- */
#if defined(SYNAPTICS_TS_DYNAMIC_RESET_SPI_ERROR_ENABLE)
static int synaptics_ts_fwctl_get_interrupt_enable(struct synaptics_ts_rmi_spi *ts, u8 *buf_p)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;

	return M_READ_FUNC(fc_p, fc_p->map_p->fn01.ctrlBase + 1, buf_p, 1);
}
#endif /* SYNAPTICS_TS_DYNAMIC_RESET_SPI_ERROR_ENABLE */

/* -------------------------------------------------------------------------- */
#if defined(SYNAPTICS_TS_DEF_MOISTURE_MODE_CONTROL_ENABLE)
static int synaptics_ts_fwctl_set_moisture_param(struct synaptics_ts_rmi_spi *ts)
{
	struct synaptics_ts_fwctl_info *fc_p = ts->fwctl_p;
	int rc;
	u8 buf[3];

	rc = M_READ_FUNC(fc_p, fc_p->map_p->fn12.ctrl.num[33].addr, buf, sizeof(buf));
	if(rc == 0){
		buf[2] = SYNAPTICS_TS_REG_PRM_MOISTURE_MAXNUMBEROFNONLOCALIZEDPUNCHOUTS;
		rc = M_WRITE_PACKET_FUNC(fc_p, fc_p->map_p->fn12.ctrl.num[33].addr, buf, sizeof(buf));
		if(rc == 0)	rc = synaptics_ts_fwctl_command_force_cal(ts);
		if(rc == 0)	rc = synaptics_ts_fwctl_f54_command_completion_wait(ts, SYNAPTICS_TS_F54_COMMAND_WAIT_POLL_COUNT, SYNAPTICS_TS_F54_COMMAND_WAIT_POLL_INTERVAL);
	}

	return rc;
}
#endif /* SYNAPTICS_TS_DEF_MOISTURE_MODE_CONTROL_ENABLE */

/* -------------------------------------------------------------------------- */
static int synaptics_ts_fwctl_init(struct synaptics_ts_rmi_spi *ts_p, void *tps_ctrl_p, struct synaptics_ts_ctrl_functbl *func_p)
{
	ts_p->fwctl_p = kzalloc(sizeof(struct synaptics_ts_fwctl_info), GFP_KERNEL);
	if(ts_p->fwctl_p == NULL){
		SYNAPTICS_TS_LOG_ERR_PRINT("memory allocation error:%s()\n", __func__);
		return -ENOMEM;
	}
	ts_p->fwctl_p->devctrl_func_p = func_p;	/* func.table spi */
	ts_p->fwctl_p->tps_ctrl_p = tps_ctrl_p;	/* struct device */

	ts_p->fwctl_p->map_p = synaptics_ts_fwctl_ic_init(ts_p);
	if(ts_p->fwctl_p->map_p == NULL){
		SYNAPTICS_TS_LOG_ERR_PRINT("map memory allocation error:%s()\n", __func__);
		kfree(ts_p->fwctl_p);
		return -ENOMEM;
	}

	return 0;
}

/* -------------------------------------------------------------------------- */
static void synaptics_ts_fwctl_deinit(struct synaptics_ts_rmi_spi *ts_p)
{
	if(ts_p->fwctl_p->map_p)	kfree(ts_p->fwctl_p->map_p);
	ts_p->fwctl_p->map_p = NULL;

	if(ts_p->fwctl_p)	kfree(ts_p->fwctl_p);
	ts_p->fwctl_p = NULL;
}

/* -------------------------------------------------------------------------- */
/* ===========================================================================*/
/* ===========================================================================*/
/* ===========================================================================*/

#define WAKEUP_REZERO_PROCESS	0
#define SLEEP_PROCESS			1

/* -------------------------------------------------------------------------- */
static int synaptics_ts_filter_dynamic_reset_ready_check(struct synaptics_ts_rmi_spi *ts, int process)
{
	int need_reset = 0;

	if(SYNAPTICS_TS_DYNAMIC_RESET_F54_COMMAND_ENABLE != 0)
	{
		u8 buf = 0xFF;

		/* M_READ_FUNC(ts, ts->map.fn54.commandBase, &buf, 1); */
		synaptics_ts_fwctl_get_AnalogCMD(ts, &buf);
		if( (buf & 0x06) != 0 ){
			need_reset = 1;
		}
	}

	#if defined(SYNAPTICS_TS_DYNAMIC_RESET_ESD_ENABLE)
		if(process == WAKEUP_REZERO_PROCESS){
			u16 ver;
			u8 esd_detect = 0;

			#if defined(SYNAPTICS_TS_DYNAMIC_RESET_ESD_FLG_CHECK_ENABLE)
			{
				u8 buf[2] = {0xFF};
				/* M_READ_FUNC(ts, fc_p->map_p->fn01.dataBase, &buf, 1); */
				synaptics_ts_fwctl_get_device_status(ts, &buf[0]);
				if( (buf[0] & 0x03) == 0x03 ){
					need_reset = 2;
					esd_detect = 1;
					SYNAPTICS_TS_LOG_ERR_PRINT("[dynamic_reset] detect ESD_FLG\n");
				}
			}
			#endif /* SYNAPTICS_TS_DYNAMIC_RESET_ESD_FLG_CHECK_ENABLE */

			if(esd_detect == 0){
				#if defined(SYNAPTICS_TS_DYNAMIC_RESET_SPI_ERROR_ENABLE)
					u8 productid_buf[30] = {0};
					u8 buf = 0x00;

					synaptics_ts_fwctl_get_productid(ts, productid_buf);
					if(strncmp(productid_buf, SYNAPTICS_TS_PRODUCTID, strlen(SYNAPTICS_TS_PRODUCTID)) == 0){
						;
					}
					else{
						SYNAPTICS_TS_LOG_ERR_PRINT("[dynamic_reset] detect Product ID Error\n");
						need_reset = 2;
					}

					ver = synaptics_ts_fwver(ts);
					if(ver==0x00 || ver==0xFF || ver==0xFFFF){
						SYNAPTICS_TS_LOG_ERR_PRINT("[dynamic_reset] detect FW Ver=0x%02X\n", ver);
						need_reset = 2;
					}

					if(ts->state_mgr.state == SYNAPTICS_TS_STATE_ACTIVE){
						synaptics_ts_fwctl_get_interrupt_enable(ts, &buf);
						if(buf != SYNAPTICS_TS_IRQ_ALL){
							SYNAPTICS_TS_LOG_ERR_PRINT("[dynamic_reset] detect Interrupt Enable Register Error(0x%02X)\n", buf);
							need_reset = 2;
						}
					}

					if(synaptics_ts_get_spi_error_detect_flg() == 1){
						SYNAPTICS_TS_LOG_ERR_PRINT("[dynamic_reset] detect spi transfer error\n");
						need_reset = 2;
					}
				#else
					ver = synaptics_ts_fwver(ts);
					if(ver==0x0000 || ver==0x00FF){
						SYNAPTICS_TS_LOG_ERR_PRINT("[dynamic_reset] detect FW Ver=0x%04X\n", ver);
						need_reset = 2;
					}
				#endif /* SYNAPTICS_TS_DYNAMIC_RESET_SPI_ERROR_ENABLE */
			}
		}
	#endif /* SYNAPTICS_TS_DYNAMIC_RESET_ESD_ENABLE */

	return need_reset;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_filter_dynamic_reset_process(struct synaptics_ts_rmi_spi *ts, int process)
{
	int rc = 0;

	synaptics_ts_mutex_lock_ctrl();
	rc = synaptics_ts_filter_dynamic_reset_ready_check(ts, process);
	synaptics_ts_mutex_unlock_ctrl();

	if(rc == 2){
		SYNAPTICS_TS_LOG_ERR_PRINT("[ESD_regulator_reset] start\n");
		synaptics_ts_irq_disable(ts);
		synaptics_ts_esd_regulator_get();
		synaptics_ts_esd_regulator_reset();
		synaptics_ts_esd_regulator_put();
		synaptics_ts_clr_spi_error_detect_flg();
		synaptics_ts_shutdown(ts);
		synaptics_ts_start(ts);
		synaptics_ts_wait_startup(ts);
		SYNAPTICS_TS_LOG_ERR_PRINT("[ESD_regulator_reset] end\n");
	}else if(rc == 1){
		synaptics_ts_shutdown(ts);
		synaptics_ts_start(ts);
		synaptics_ts_wait_startup(ts);
	}

	return rc;
}

/* -------------------------------------------------------------------------- */
static void synaptics_ts_filter_dynamic_reset_sleep_process(struct synaptics_ts_rmi_spi *ts)
{
	synaptics_ts_filter_dynamic_reset_process(ts, SLEEP_PROCESS);
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_filter_dynamic_reset_wakeup_rezero_process(struct synaptics_ts_rmi_spi *ts)
{
	int ret = 0;

	ret = synaptics_ts_filter_dynamic_reset_process(ts, WAKEUP_REZERO_PROCESS);

	return ret;
}
/* -------------------------------------------------------------------------- */

/* ===========================================================================*/
/* ===========================================================================*/
/* ===========================================================================*/
/* -------------------------------------------------------------------------- */
struct synaptics_ts_rmi_spi;

static int synaptics_ts_spi_error_detect_flg = 0;

static int synaptics_ts_spi_write_fw_data(void *spi, u16 addr, u8 *buf, u16 blockSize);
static void synaptics_ts_spi_write_async_spicomplete(void *arg);
static int synaptics_ts_spi_write_async(void *spi, u16 addr, u8 data);
static int synaptics_ts_spi_write_block(void *spi, u16 addr, u8 *data, u32 size);
static int synaptics_ts_spi_write(void *spi, u16 addr, u8 data);

static int synaptics_ts_spi_read_block(void *spi, u16 addr, u8 *readbuf, u32 size, u8 *buf);
static int synaptics_ts_spi_read(void *spi, u16 addr, u8 *buf, u32 size);
static void synaptics_ts_spi_one_cs_spicomplete(void *arg);

static int synaptics_ts_spi_write_packet(void *spi, u16 addr, u8 *data, u32 size);
static int synaptics_ts_spi_read_packet (void *spi, u16 addr, u8 *buf,  u32 size);
static int synaptics_ts_spi_active(void *spi);
static int synaptics_ts_spi_standby(void *spi);

/* -------------------------------------------------------------------------- */
#if defined(SYNAPTICS_TS_DYNAMIC_RESET_SPI_ERROR_ENABLE)
static int synaptics_ts_get_spi_error_detect_flg(void)
{
	return synaptics_ts_spi_error_detect_flg;
}
#endif /* SYNAPTICS_TS_DYNAMIC_RESET_SPI_ERROR_ENABLE */

static void synaptics_ts_clr_spi_error_detect_flg(void)
{
	synaptics_ts_spi_error_detect_flg = 0;
}

/* -------------------------------------------------------------------------- */
static int synaptics_ts_spi_write_fw_data(void *spi, u16 addr, u8 *buf, u16 blockSize)
{
	struct spi_message	message;
	struct spi_transfer	t;
	u8					tx_buf[20];
	int					status = 0;
	int					i;
	int					retry = SYNAPTICS_TS_SPI_RETRY_COUNT;

	do{
		memset(&t, 0, sizeof(t));

		tx_buf[0] = (addr >> 8) & 0xff;
		tx_buf[1] = addr & 0xff;

		for(i = 0; i < blockSize; i++){
			tx_buf[2+i] = buf[i];
		}

		spi_message_init(&message);

		t.tx_buf 		= tx_buf;
		t.rx_buf 		= NULL;
		t.len    		= 2+blockSize;
		t.speed_hz		= SYNAPTICS_TS_SY3X00_SPI_CLOCK_WRITE_SPEED;
		#if defined(CONFIG_SPI_DEASSERT_WAIT_SH)
			t.deassert_wait	= SYNAPTICS_TS_SY3X00_SPI_CLOCK_WRITE_WAIT;
		#else
			t.delay_usecs	= SYNAPTICS_TS_SY3X00_SPI_CLOCK_WRITE_WAIT;
		#endif /* CONFIG_SPI_DEASSERT_WAIT_SH */
		spi_message_add_tail(&t, &message);

		status = spi_sync((struct spi_device *)spi, &message);

		if(status){
			msleep(SYNAPTICS_TS_SPI_RETRY_WAIT);
		}
	}while(status != 0 && retry-- > 0);

	if(status){
		SYNAPTICS_TS_LOG_ERR_PRINT("spi write error\n");
	}
	return status;
}

/* -----------------------------------------------------------------------------------
 */
static void synaptics_ts_spi_write_async_spicomplete(void *arg)
{
	complete(arg);
	udelay(SYNAPTICS_TS_SY3X00_SPI_TANSACTION_WRITE_WAIT);
}
static int synaptics_ts_spi_write_async(void *spi, u16 addr, u8 data)
{
	DECLARE_COMPLETION_ONSTACK(done);
	struct spi_message	message;
	struct spi_transfer	t;
	u8					tx_buf[3];
	int					status;

	memset(&t, 0, sizeof(t));

	spi_message_init(&message);
	spi_message_add_tail(&t, &message);
	t.tx_buf 		= tx_buf;
	t.rx_buf 		= NULL;
	t.len    		= 3;
	t.speed_hz		= SYNAPTICS_TS_SY3X00_SPI_CLOCK_WRITE_SPEED;
	#if defined(CONFIG_SPI_DEASSERT_WAIT_SH)
		t.deassert_wait	= SYNAPTICS_TS_SY3X00_SPI_CLOCK_WRITE_WAIT;
	#else
		t.delay_usecs	= SYNAPTICS_TS_SY3X00_SPI_CLOCK_WRITE_WAIT;
	#endif /* CONFIG_SPI_DEASSERT_WAIT_SH */

	tx_buf[0] = (addr >> 8) & 0xff;
	tx_buf[1] = addr & 0xff;
	tx_buf[2] = data;

	message.complete = synaptics_ts_spi_write_async_spicomplete;
	message.context  = &done;
	status = spi_async((struct spi_device *)spi, &message);
	if(status == 0){
		wait_for_completion(&done);
		status = message.status;
	}
	message.context = NULL;

	return status;
}

static int synaptics_ts_spi_write_block(void *spi, u16 addr, u8 *data, u32 size)
{
	struct spi_message	message;
	struct spi_transfer	t_local[1 + SYNAPTICS_TS_SY3X00_SPIBLOCKWRITE_BUFSIZE];
	struct spi_transfer	*t;
	u8					tx_buf[2];
	int					status;
	int 				i;
	int 				allocSize = 0;

	if(size > SYNAPTICS_TS_SY3X00_SPIBLOCKWRITE_BUFSIZE){
		allocSize = sizeof(struct spi_transfer) * (1 + size);
		t = (struct spi_transfer *)kzalloc(allocSize, GFP_KERNEL);
		if(t == NULL){
			return -ENOMEM;
		}
		memset(t, 0, allocSize);
	} else {
		t = t_local;
		memset(t, 0, sizeof(t_local));
	}

	tx_buf[0] = (addr >> 8) & 0xff;
	tx_buf[1] = addr & 0xff;

	spi_message_init(&message);

	t[0].tx_buf 		= tx_buf;
	t[0].rx_buf 		= NULL;
	t[0].len    		= 2;
	t[0].speed_hz		= SYNAPTICS_TS_SY3X00_SPI_CLOCK_WRITE_SPEED;
	#if defined(CONFIG_SPI_DEASSERT_WAIT_SH)
		t[0].deassert_wait	= SYNAPTICS_TS_SY3X00_SPI_CLOCK_WRITE_WAIT;
	#else
		t[0].delay_usecs	= SYNAPTICS_TS_SY3X00_SPI_CLOCK_WRITE_WAIT;
	#endif /* CONFIG_SPI_DEASSERT_WAIT_SH */

	spi_message_add_tail(&t[0], &message);

	for(i = 0; i < size; i++){
		t[i+1].tx_buf 		= &data[i];
		t[i+1].rx_buf 		= NULL;
		t[i+1].len    		= 1;
		t[i+1].speed_hz		= SYNAPTICS_TS_SY3X00_SPI_CLOCK_WRITE_SPEED;
		#if defined(CONFIG_SPI_DEASSERT_WAIT_SH)
			t[i+1].deassert_wait	= SYNAPTICS_TS_SY3X00_SPI_CLOCK_WRITE_WAIT;
		#else
			t[i+1].delay_usecs	= SYNAPTICS_TS_SY3X00_SPI_CLOCK_WRITE_WAIT;
		#endif /* CONFIG_SPI_DEASSERT_WAIT_SH */
		spi_message_add_tail(&t[i+1], &message);
	}

	status = spi_sync((struct spi_device *)spi, &message);

	if(allocSize > 0){
		kfree(t);
	}

	return status;
}

static int synaptics_ts_spi_write(void *spi, u16 addr, u8 data)
{
	int retry = SYNAPTICS_TS_SPI_RETRY_COUNT;
	int err;

	do{
		err = synaptics_ts_spi_write_async(spi, addr, data);
		if(err){
			msleep(SYNAPTICS_TS_SPI_RETRY_WAIT);
		}
	}while(err != 0 && retry-- > 0);

	if(err){
		synaptics_ts_spi_error_detect_flg = 1;
		SYNAPTICS_TS_LOG_ERR_PRINT("spi write error\n");
	}

	return err;
}

static void synaptics_ts_spi_one_cs_spicomplete(void *arg)
{
	complete(arg);
	udelay(SYNAPTICS_TS_SY3X00_SPI_TANSACTION_READ_WAIT);
}
static int synaptics_ts_spi_read_block(void *spi, u16 addr, u8 *readbuf, u32 size, u8 *buf)
{
	DECLARE_COMPLETION_ONSTACK(done);
	struct spi_message	message;
	struct spi_transfer	t;
	u8 *txbuf_p;
	u8 *rxbuf_p;
	int status;
	int i;

	memset(&t, 0, sizeof(t));
	memset(buf, 0, (size+2*2));

	txbuf_p = buf;
	rxbuf_p = buf + sizeof(u8)*(size + 2);

	txbuf_p[0] = ((addr >> 8) & 0xff) | 0x80;
	txbuf_p[1] = addr & 0xff;

	spi_message_init(&message);
	spi_message_add_tail(&t, &message);

	t.tx_buf		= txbuf_p;
	t.rx_buf  		= rxbuf_p;
	t.len			= size + 2;
	t.bits_per_word	= 8;
	t.speed_hz		= SYNAPTICS_TS_SY3X00_SPI_CLOCK_READ_SPEED;
	#if defined(CONFIG_SPI_DEASSERT_WAIT_SH)
		t.deassert_wait	= SYNAPTICS_TS_SY3X00_SPI_CLOCK_READ_WAIT;
	#else
		t.delay_usecs	= SYNAPTICS_TS_SY3X00_SPI_CLOCK_READ_WAIT;
	#endif /* CONFIG_SPI_DEASSERT_WAIT_SH */

	message.complete = synaptics_ts_spi_one_cs_spicomplete;
	message.context  = &done;
	status = spi_async((struct spi_device *)spi, &message);
	if(status == 0){
		wait_for_completion(&done);
		status = message.status;
	}
	message.context = NULL;

	rxbuf_p += 2;
	for(i = 0;i < size;i++){
		*readbuf++ = *rxbuf_p++;
	}

	return status;
}
static int synaptics_ts_spi_read(void *spi, u16 addr, u8 *buf, u32 size)
{
	int status = 0;
	int	i;
	u32	s;
	u8 transbuf[(SYNAPTICS_TS_SY3X00_SPIBLOCK_BUFSIZE+2)*2];
	int retry = SYNAPTICS_TS_SPI_RETRY_COUNT;

	do{
		s = size;
		for(i=0;i<size;i+=SYNAPTICS_TS_SY3X00_SPIBLOCK_BUFSIZE){
			status = synaptics_ts_spi_read_block(spi,
				addr+i,
				buf+i,
				(s>SYNAPTICS_TS_SY3X00_SPIBLOCK_BUFSIZE)?(SYNAPTICS_TS_SY3X00_SPIBLOCK_BUFSIZE):(s),
				transbuf);
			//
			if(status){
				msleep(SYNAPTICS_TS_SPI_RETRY_WAIT);
				break;
			}
			s -= SYNAPTICS_TS_SY3X00_SPIBLOCK_BUFSIZE;
		}
	}while(status != 0 && retry-- > 0);

	if(status){
		synaptics_ts_spi_error_detect_flg = 1;
		SYNAPTICS_TS_LOG_ERR_PRINT("spi read error\n");
	}

	return status;
}

static int synaptics_ts_spi_write_packet(void *spi, u16 addr, u8 *data, u32 size)
{
	int status = 0;
	int retry = SYNAPTICS_TS_SPI_RETRY_COUNT;

	do{
		status = synaptics_ts_spi_write_block(spi,
			addr,
			data,
			size);
		//
		if(status){
			msleep(SYNAPTICS_TS_SPI_RETRY_WAIT);
		}
	}while(status != 0 && retry-- > 0);

	if(status){
		synaptics_ts_spi_error_detect_flg = 1;
		SYNAPTICS_TS_LOG_ERR_PRINT("spi write error\n");
	}

	return status;
}

static int synaptics_ts_spi_read_packet(void *spi, u16 addr, u8 *buf, u32 size)
{
	int status = 0;
	int	i;
	u32	s;
	u8 transbuf[(SYNAPTICS_TS_SY3X00_SPIBLOCK_BUFSIZE+2)*2];
	int retry = SYNAPTICS_TS_SPI_RETRY_COUNT;
	u16 addr_org = addr;

	do{
		s = size;
		for(i=0;i<size;i+=SYNAPTICS_TS_SY3X00_SPIBLOCK_BUFSIZE){
			status = synaptics_ts_spi_read_block(spi,
				addr,
				buf+i,
				(s>SYNAPTICS_TS_SY3X00_SPIBLOCK_BUFSIZE)?(SYNAPTICS_TS_SY3X00_SPIBLOCK_BUFSIZE):(s),
				transbuf);
			//
			if(status){
				msleep(SYNAPTICS_TS_SPI_RETRY_WAIT);
				addr = addr_org;
				break;
			}
			s -= SYNAPTICS_TS_SY3X00_SPIBLOCK_BUFSIZE;
			addr = 0x7fff;	/* specifying no address after first read */
		}
	}while(status != 0 && retry-- > 0);

	if(status){
		synaptics_ts_spi_error_detect_flg = 1;
		SYNAPTICS_TS_LOG_ERR_PRINT("spi read error\n");
	}

	return status;
}


/* -----------------------------------------------------------------------------------
*/
static int synaptics_ts_spi_active(void *spi)
{
	#if defined( SYNAPTICS_TS_SPICLOCK_CONTROL_ENABLE )
		extern	void sh_spi_tps_active(struct spi_device *spi);

		sh_spi_tps_active((struct spi_device *)spi);
	#endif /* SYNAPTICS_TS_SPICLOCK_CONTROL_ENABLE */

	return 0;
}

/* -----------------------------------------------------------------------------------
*/
static int synaptics_ts_spi_standby(void *spi)
{
	#if defined( SYNAPTICS_TS_SPICLOCK_CONTROL_ENABLE )
		extern	void sh_spi_tps_standby(struct spi_device *spi);

		sh_spi_tps_standby((struct spi_device *)spi);
	#endif /* SYNAPTICS_TS_SPICLOCK_CONTROL_ENABLE */

	return 0;
}

/* -----------------------------------------------------------------------------------
*/
static const struct synaptics_ts_ctrl_functbl TpsCtrl_SpiFuncTbl = {
	.firmware_write_f = synaptics_ts_spi_write_fw_data,
	.block_write_f    = synaptics_ts_spi_write_block,
	.block_read_f     = synaptics_ts_spi_read_block,
	.write_f          = synaptics_ts_spi_write,
	.read_f           = synaptics_ts_spi_read,
	.packet_write_f   = synaptics_ts_spi_write_packet,
	.packet_read_f    = synaptics_ts_spi_read_packet,
	.active_f         = synaptics_ts_spi_active,
	.standby_f        = synaptics_ts_spi_standby,
};

/* -----------------------------------------------------------------------------------
*/
static int synaptics_ts_spi_probe(struct spi_device *spi_p)
{
	extern	int synaptics_ts_rmi_core_probe( struct device *ctrl_dev_p,
									struct synaptics_ts_ctrl_functbl *func_p,
									void *ctrl_p,
									char *modalias,
									int gpio_irq);
	int result;

	/* ---------------------------------------------------------------- */
	result = spi_setup(spi_p);
	if(result < 0){
		goto fail_err;
	}

	/* ---------------------------------------------------------------- */
	result = synaptics_ts_rmi_core_probe(
							&spi_p->dev,
							(struct synaptics_ts_ctrl_functbl*)&TpsCtrl_SpiFuncTbl,
							(void *)spi_p,
							spi_p->modalias,
							spi_p->irq );
	if(result){
		goto fail_err;
	}

	/* ---------------------------------------------------------------- */
	/*	no available
		spi_set_drvdata(spi_p, ts_p); -> dev_set_drvdata(&spi->dev, ts_p); 
	*/

	return 0;
	/* ---------------------------------------------------------------- */


fail_err:
	return result;
}

/* -----------------------------------------------------------------------------------
*/
static int synaptics_ts_spi_remove(struct spi_device *spi_p)
{
	extern int synaptics_ts_rmi_core_remove(struct synaptics_ts_rmi_spi *, struct device *);
	struct synaptics_ts_rmi_spi *ts_p = spi_get_drvdata(spi_p);
	int ret = synaptics_ts_rmi_core_remove(ts_p, &spi_p->dev);

	return ret;
}

/* -----------------------------------------------------------------------------------
*/
static int synaptics_ts_spi_suspend(struct device *dev)
{
	extern int synaptics_ts_rmi_core_suspend(struct synaptics_ts_rmi_spi *);
	struct synaptics_ts_rmi_spi *ts_p = (struct synaptics_ts_rmi_spi*)dev_get_drvdata(dev);
	int ret = synaptics_ts_rmi_core_suspend(ts_p);

	return ret;
}
/* -----------------------------------------------------------------------------------
*/
static int synaptics_ts_spi_resume(struct device *dev)
{
	extern int synaptics_ts_rmi_core_resume(struct synaptics_ts_rmi_spi *);
	struct synaptics_ts_rmi_spi *ts_p = (struct synaptics_ts_rmi_spi*)dev_get_drvdata(dev);
	int ret = synaptics_ts_rmi_core_resume(ts_p);

	return ret;
}

/* -----------------------------------------------------------------------------------
*/
#ifdef CONFIG_OF // Open firmware must be defined for dts useage
static struct of_device_id synaptics_ts_rmi_table[] = {
	{ . compatible = "synaptics_ts" ,}, // Compatible node must match dts
	{ },
};
#endif

static const struct dev_pm_ops synaptics_ts_spi_pm_ops = {
	.suspend	= synaptics_ts_spi_suspend,
	.resume		= synaptics_ts_spi_resume,
};

static struct spi_driver synaptics_ts_spi_driver = {
	.probe		= synaptics_ts_spi_probe,
	.remove		= synaptics_ts_spi_remove,
	.driver		= {
		#ifdef CONFIG_OF // Open firmware must be defined for dts useage
			.of_match_table = synaptics_ts_rmi_table,
		#endif
		.name = "synaptics_ts",
		.owner = THIS_MODULE,
		.pm = &synaptics_ts_spi_pm_ops,
	},
};

/* -----------------------------------------------------------------------------------
*/
static int __init synaptics_ts_spi_init(void)
{
	return spi_register_driver(&synaptics_ts_spi_driver);
}
module_init(synaptics_ts_spi_init);

/* -----------------------------------------------------------------------------------
*/
static void __exit synaptics_ts_spi_exit(void)
{
	spi_unregister_driver(&synaptics_ts_spi_driver);
}
module_exit(synaptics_ts_spi_exit);

/* -----------------------------------------------------------------------------------
*/
//==============================================================


MODULE_DESCRIPTION("Synaptics TouchScreen driver");
MODULE_LICENSE("GPL v2");
