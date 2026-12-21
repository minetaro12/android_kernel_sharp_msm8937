/* drivers/misc/shbatt/shbatt_kerl.c
 *
 * Copyright (C) 2017 SHARP CORPORATION All rights reserved.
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

/*+-----------------------------------------------------------------------------+*/
/*| @ DEFINE COMPILE SWITCH :                                                   |*/
/*+-----------------------------------------------------------------------------+*/
/* NONE.. */

/*+-----------------------------------------------------------------------------+*/
/*| @ INCLUDE FILE :                                                            |*/
/*+-----------------------------------------------------------------------------+*/

#include <linux/types.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/cdev.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/sched.h>
#include <linux/power_supply.h>
#include <linux/wakelock.h>
#include <linux/gpio.h>
#include <linux/poll.h>
#include <linux/alarmtimer.h>	/* Timer */
#include <linux/time.h>	/* Timer */
#include <linux/qpnp/qpnp-adc.h>
#include <linux/namei.h>

#include "misc/shbatt_kerl.h"
#include "shbatt_type.h"
#include "misc/shpwr_log.h"
#include "soc/qcom/sh_smem.h"
#include "sharp/shdiag_smd.h"
#ifdef CONFIG_SHARP_SHTERM
#include "misc/shterm_k.h"
#endif /* CONFIG_SHARP_SHTERM */
#include <linux/cpufreq.h>

/*+-----------------------------------------------------------------------------+*/
/*| @ LOCAL MACRO DECLARE :                                                     |*/
/*+-----------------------------------------------------------------------------+*/
#ifdef pr_fmt
#undef pr_fmt
#endif

#define pr_fmt(fmt) "SHBATT:%s: " fmt, __func__

#define SHBATT_ERROR(x...)	SHPWR_LOG(SHPWR_LOG_LEVEL_ERR,SHPWR_LOG_TYPE_BATT,x)
#define SHBATT_INFO(x...)	SHPWR_LOG(SHPWR_LOG_LEVEL_INFO,SHPWR_LOG_TYPE_BATT,x)
#define SHBATT_TRACE(x...)	SHPWR_LOG(SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,x)

#define SHBATT_DEV_NAME						"shbatt"
#define SHBATT_OF_DEV_NAME					"sharp,shbatt"
#define SHBATT_ATTR_ARRAY_END_NAME			"END_NULL"

#define SHBATT_WAKE_CTL(x)										\
{																\
	do															\
	{															\
		if(x == 0)												\
		{														\
			SHBATT_TRACE("[P] %s SHBATT_WAKE_CTL(0) call shbatt_wake_lock_num=%d \n",__FUNCTION__, atomic_read(&shbatt_wake_lock_num));	\
			if(atomic_dec_return(&shbatt_wake_lock_num) == 0)	\
			{													\
				wake_unlock(&shbatt_wake_lock); 				\
				SHBATT_TRACE("[P] %s SHBATT_WAKE_CTL(0) done shbatt_wake_lock_num=%d \n",__FUNCTION__, atomic_read(&shbatt_wake_lock_num));	\
			}													\
		}														\
		else													\
		{														\
			SHBATT_TRACE("[P] %s SHBATT_WAKE_CTL(1) call shbatt_wake_lock_num=%d \n",__FUNCTION__, atomic_read(&shbatt_wake_lock_num));	\
			if(atomic_inc_return(&shbatt_wake_lock_num) == 1)	\
			{													\
				SHBATT_TRACE("[P] %s SHBATT_WAKE_CTL(1) done shbatt_wake_lock_num=%d \n",__FUNCTION__, atomic_read(&shbatt_wake_lock_num));	\
				wake_lock(&shbatt_wake_lock);					\
			}													\
		}														\
	} while(0); 												\
}

#define SHBATT_ATTR_END											\
{																\
	.attr  =													\
	{															\
		.name = SHBATT_ATTR_ARRAY_END_NAME,						\
		.mode = S_IRUGO | S_IWUSR | S_IWGRP						\
	},															\
	.show  = NULL,												\
	.store = NULL,												\
}

/*+-----------------------------------------------------------------------------+*/
/*| @ VALUE DEFINE DECLARE :                                                    |*/
/*+-----------------------------------------------------------------------------+*/
/* wake_lock */
#define SHBATT_LOCK_FUNC_LEN				64	/* SH_PWR_DEBUG T.B.D */

/*+-----------------------------------------------------------------------------+*/
/*| @ ENUMERATION DECLARE :                                                     |*/
/*+-----------------------------------------------------------------------------+*/
typedef enum
{
	SHBATT_TASK_COMMAND_LOCK,
	SHBATT_MUTEX_TYPE_NUM
}shbatt_kernel_mutex_type;

/*+-----------------------------------------------------------------------------+*/
/*| @ STRUCT & UNION DECLARE :                                                  |*/
/*+-----------------------------------------------------------------------------+*/

/* NONE.. */

/*+-----------------------------------------------------------------------------+*/
/*| @ EXTERN VARIABLE :                                                         |*/
/*+-----------------------------------------------------------------------------+*/

/* NONE.. */

/*+-----------------------------------------------------------------------------+*/
/*| @ PUBLIC VARIABLE :                                                         |*/
/*+-----------------------------------------------------------------------------+*/

/* NONE.. */

/*+-----------------------------------------------------------------------------+*/
/*| @ STATIC VARIABLE :                                                         |*/
/*+-----------------------------------------------------------------------------+*/

static bool						shbatt_task_is_initialized = false;
static struct wake_lock			shbatt_wake_lock;
static atomic_t					shbatt_wake_lock_num;

static dev_t					shbatt_dev;
static int						shbatt_major;
static int						shbatt_minor;
static struct cdev				shbatt_cdev;
static struct class*			shbatt_dev_class;

/* Timer */
static spinlock_t				shbatt_pkt_lock;
static struct mutex				shbatt_task_lock;
static struct workqueue_struct*	shbatt_task_workqueue_p;
#ifdef CONFIG_SHARP_SHTERM
static shbatt_packet_t			shbatt_pkt[16];
#endif /* CONFIG_SHARP_SHTERM */

/* wake_lock */
static struct timespec			shbatt_lock_time[SHBATT_MUTEX_TYPE_NUM];
static struct timespec			shbatt_unlock_time[SHBATT_MUTEX_TYPE_NUM];
static char						shbatt_lock_func[SHBATT_MUTEX_TYPE_NUM][SHBATT_LOCK_FUNC_LEN];

struct shbatt_chip {
	struct qpnp_vadc_chip        *pm_vadc_dev;
	struct qpnp_vadc_chip        *pmi_vadc_dev;
};

static struct shbatt_chip *the_chip = NULL;

#ifdef CONFIG_SHARP_SHTERM
static int shbatt_cur_depleted_val = 100;

static int shbatt_avr_depleted_val = 0;
#endif /* CONFIG_SHARP_SHTERM */

#define NO_MOTION_RANGE 80
static int no_motion_range = NO_MOTION_RANGE;
module_param_named(
	no_motion_range, no_motion_range,
	int, S_IRUSR | S_IWUSR
);

/*+-----------------------------------------------------------------------------+*/
/*| @ EXTERN FUNCTION PROTO TYPE DECLARE :                                      |*/
/*+-----------------------------------------------------------------------------+*/

/* NONE.. */

/*+-----------------------------------------------------------------------------+*/
/*| @ LOCAL FUNCTION PROTO TYPE DECLARE :                                       |*/
/*+-----------------------------------------------------------------------------+*/
static int shbatt_drv_create_device( void );

/* task */
#ifdef CONFIG_SHARP_SHTERM
static void shbatt_task(
	struct work_struct*			work_p );

static void shbatt_task_cmd_invalid(
	shbatt_packet_t*			pkt_p );

static void shbatt_task_cmd_battlog_event(
	shbatt_packet_t*			pkt_p );

static shbatt_result_t shbatt_seq_battlog_event(
	int							evt );

/* Timer */
static shbatt_packet_t* shbatt_task_get_packet( void );

static void shbatt_task_free_packet(
	shbatt_packet_t*			pkt );

/* wake_lock */
static void shbatt_seq_lock_task_mutex(
	shbatt_kernel_mutex_type	type,
	const char*					func );

static void shbatt_seq_unlock_task_mutex(
	shbatt_kernel_mutex_type	type,
	const char*					func );

static bool shbatt_check_no_motion(void);
#endif /* CONFIG_SHARP_SHTERM */

/*+-----------------------------------------------------------------------------+*/
/*| @ PLATFORM DRIVER MODULE PROTO TYPE DECLARE :                               |*/
/*+-----------------------------------------------------------------------------+*/
/* attribute store */

/* driver I/F */
static int shbatt_drv_open(
	struct inode*				in_p,
	struct file*				fi_p );

static int shbatt_drv_release(
	struct inode*				in_p,
	struct file*				fi_p );

static unsigned int shbatt_drv_poll(
	struct file*				fi_p,
	poll_table*					wait_p );

static long shbatt_drv_ioctl(
	struct file*				fi_p,
	unsigned int				cmd,
	unsigned long				arg );

static int shbatt_drv_probe(
	struct platform_device*		dev_p );

static int shbatt_drv_remove(
	struct platform_device*		dev_p );

static void shbatt_drv_shutdown(
	struct platform_device*		dev_p );

static int shbatt_drv_resume(
	struct platform_device*		dev_p);

static int shbatt_drv_suspend(
	struct platform_device*		dev_p,
	pm_message_t				state );

static int __init shbatt_drv_module_init( void );
static void __exit shbatt_drv_module_exit( void );

bool is_shbatt_task_initialized( void );

/*+-----------------------------------------------------------------------------+*/
/*| @ FUNCTION TABLE PROTO TYPE DECLARE :                                       |*/
/*+-----------------------------------------------------------------------------+*/
static struct file_operations shbatt_fops =
{
	.owner			= THIS_MODULE,
	.open			= shbatt_drv_open,
	.release		= shbatt_drv_release,
	.poll			= shbatt_drv_poll,
	.unlocked_ioctl	= shbatt_drv_ioctl,
	.compat_ioctl	= shbatt_drv_ioctl,
};

#ifdef CONFIG_OF
static struct of_device_id shbatt_match_table[] = {
	{ .compatible = SHBATT_OF_DEV_NAME },
	{}
};
#else  /* CONFIG_OF */
#define shbatt_match_table NULL;
#endif /* CONFIG_OF */

static struct platform_driver shbatt_platform_driver = {
	.probe		= shbatt_drv_probe,
	.remove		= shbatt_drv_remove,
	.shutdown	= shbatt_drv_shutdown,
	.driver		= {
		.name	= SHBATT_DEV_NAME,
		.owner	= THIS_MODULE,
		.of_match_table = shbatt_match_table,
	},
	.resume		= shbatt_drv_resume,
	.suspend	= shbatt_drv_suspend,
};

/* Timer */
#ifdef CONFIG_SHARP_SHTERM
static void (*const shbatt_task_cmd_func[])( shbatt_packet_t* pkt_p ) =
{
	shbatt_task_cmd_invalid,									/* SHBATT_TASK_CMD_INVALID */
	shbatt_task_cmd_battlog_event,								/* SHBATT_TASK_CMD_BATTLOG_EVENT */
};
#endif /* CONFIG_SHARP_SHTERM */

/*+-----------------------------------------------------------------------------+*/
/*| @ PUBLIC FUNCTION'S CODE AREA :                                             |*/
/*+-----------------------------------------------------------------------------+*/

/*+-----------------------------------------------------------------------------+*/
/*| @ LOCAL FUNCTION'S CODE AREA :                                              |*/
/*+-----------------------------------------------------------------------------+*/

static int shbatt_drv_create_device( void )
{
	struct device*				dev_p;
	int							ret;

	SHBATT_TRACE("[S] %s \n",__FUNCTION__);

	ret = alloc_chrdev_region(&shbatt_dev,0,1,SHBATT_DEV_NAME);

	if(ret < 0)
	{
		SHBATT_ERROR("%s : alloc_chrdev_region failed. ret = %d\n",__FUNCTION__,ret);
		goto create_device_exit_0;
	}

	shbatt_major = MAJOR(shbatt_dev);
	shbatt_minor = MINOR(shbatt_dev);

	cdev_init(&shbatt_cdev,&shbatt_fops);

	shbatt_cdev.owner = THIS_MODULE;

	ret = cdev_add(&shbatt_cdev,shbatt_dev,1);

	if(ret < 0)
	{
		SHBATT_ERROR("%s : cdev_add failed. ret = %d\n",__FUNCTION__,ret);
		goto create_device_exit_1;
	}

	shbatt_dev_class = class_create(THIS_MODULE,SHBATT_DEV_NAME);

	if(IS_ERR(shbatt_dev_class))
	{
		ret = PTR_ERR(shbatt_dev_class);
		SHBATT_ERROR("%s : class_create failed. ret = %d\n",__FUNCTION__,ret);
		goto create_device_exit_2;
	}

	dev_p = device_create(shbatt_dev_class,NULL,shbatt_dev,&shbatt_cdev,SHBATT_DEV_NAME);

	if(IS_ERR(dev_p))
	{
		ret = PTR_ERR(dev_p);
		SHBATT_ERROR("%s : device_create failed. ret = %d\n",__FUNCTION__,ret);
		goto create_device_exit_3;
	}


	SHBATT_TRACE("[E] %s \n",__FUNCTION__);

	return ret;

create_device_exit_3:
	class_destroy(shbatt_dev_class);

create_device_exit_2:
	cdev_del(&shbatt_cdev);

create_device_exit_1:
	unregister_chrdev_region(shbatt_dev,1);

create_device_exit_0:

	return ret;
}

#ifdef CONFIG_SHARP_SHTERM
static void shbatt_task(
	struct work_struct*			work_p
){
	shbatt_packet_t*			pkt_p;

	shbatt_seq_lock_task_mutex( SHBATT_TASK_COMMAND_LOCK,
								__FUNCTION__ );

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[S] %s()\n", __FUNCTION__);

	pkt_p = (shbatt_packet_t*)work_p;

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"shbatt_task %d \n",pkt_p->hdr.cmd );

	if(pkt_p->hdr.cmd < NUM_SHBATT_TASK_CMD)
	{
		SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
					"shbatt_task OK \n");
		shbatt_task_cmd_func[pkt_p->hdr.cmd](pkt_p);
	}
	else
	{
		SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
					"shbatt_task NG \n");
		shbatt_task_cmd_invalid(pkt_p);
	}

	SHBATT_WAKE_CTL(0);

	shbatt_task_free_packet(pkt_p);

	shbatt_seq_unlock_task_mutex( SHBATT_TASK_COMMAND_LOCK,
								__FUNCTION__ );

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[E] %s()\n", __FUNCTION__ );
}

static void shbatt_task_cmd_invalid(
	shbatt_packet_t*			pkt_p
){
	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[S] %s()\n", __FUNCTION__);
	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[E] %s()\n", __FUNCTION__ );
}

static void shbatt_task_cmd_battlog_event(
	shbatt_packet_t*			pkt_p
){
	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[S] %s()\n", __FUNCTION__);

	shbatt_seq_battlog_event(pkt_p->prm.evt);

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[E] %s()\n", __FUNCTION__ );
}

static shbatt_packet_t* shbatt_task_get_packet( void )
{
	int							idx;
	unsigned long				flags;
	shbatt_packet_t*			ret = NULL;

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[S] %s()\n", __FUNCTION__);

	spin_lock_irqsave( &shbatt_pkt_lock, flags );

	for( idx = 0; idx < 16; idx++ )
	{
		if( shbatt_pkt[idx].is_used == false )
		{
			shbatt_pkt[idx].is_used = true;

			ret = &shbatt_pkt[idx];

			break;
		}
	}

	spin_unlock_irqrestore( &shbatt_pkt_lock, flags );

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[E] %s()\n", __FUNCTION__ );

	return ret;
}

static void shbatt_task_free_packet(
	shbatt_packet_t*			pkt
){
	unsigned long				flags;

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[S] %s()\n", __FUNCTION__);

	spin_lock_irqsave( &shbatt_pkt_lock, flags );

	pkt->is_used = false;

	spin_unlock_irqrestore( &shbatt_pkt_lock, flags );

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[E] %s()\n", __FUNCTION__ );

	return;
}

/* wake_lock */
static void shbatt_seq_lock_task_mutex(
	shbatt_kernel_mutex_type	type,
	const char*					func
){
	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[S] %s()\n",__FUNCTION__);

	strncpy( &shbatt_lock_func[type][0], func, SHBATT_LOCK_FUNC_LEN - 1 );
	get_monotonic_boottime( &shbatt_lock_time[type] );

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG, SHPWR_LOG_TYPE_BATT,
				"[P] %s() lock start\n", &shbatt_lock_func[type][0] );

	mutex_lock(&shbatt_task_lock);

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[E] %s()\n",__FUNCTION__);
}

static void shbatt_seq_unlock_task_mutex(
	shbatt_kernel_mutex_type	type,
	const char*					func
){
	struct timespec						diff;

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[S] %s()\n",__FUNCTION__);

	mutex_unlock(&shbatt_task_lock);
	get_monotonic_boottime( &shbatt_unlock_time[type] );

	memset(&diff, 0x00, sizeof( diff ) );
	diff = timespec_sub( shbatt_unlock_time[type], shbatt_lock_time[type] );

	SHPWR_LOG( SHPWR_LOG_LEVEL_NOTICE, SHPWR_LOG_TYPE_BATT,
				"[P] %s() locktime:%lu.%09lu\n", &shbatt_lock_func[type][0], diff.tv_sec, diff.tv_nsec );

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[E] %s()\n",__FUNCTION__);
}

shbatt_result_t shbatt_api_battlog_event(
	shbattlog_event_num			evt
){
	shbatt_packet_t*			pkt_p;

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[S] %s()\n",__FUNCTION__);

	if(shbatt_task_is_initialized == false)
	{
		return SHBATT_RESULT_REJECTED;
	}

	pkt_p = shbatt_task_get_packet();

	if(pkt_p == NULL)
	{
		return SHBATT_RESULT_REJECTED;
	}

	SHBATT_WAKE_CTL(1);

	pkt_p->hdr.cmd		= SHBATT_TASK_CMD_BATTLOG_EVENT;
	pkt_p->hdr.cmp_p	= NULL;
	pkt_p->hdr.ret_p	= NULL;
	pkt_p->prm.evt		= evt;

	INIT_WORK((struct work_struct*)pkt_p,shbatt_task);

	queue_work(shbatt_task_workqueue_p,(struct work_struct*)pkt_p);

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[E] %s()\n",__FUNCTION__);

	return SHBATT_RESULT_SUCCESS;
}

shbatt_result_t shbatt_api_battlog_charge_status(
	int			status
){
	int charge_status_event = SHBATTLOG_EVENT_NONE;
	static int pre_charge_status_event = SHBATTLOG_EVENT_NONE;

	switch (status) {
	case POWER_SUPPLY_STATUS_CHARGING:
		charge_status_event = SHBATTLOG_EVENT_CHG_START;
		break;
	case POWER_SUPPLY_STATUS_DISCHARGING:
		charge_status_event = SHBATTLOG_EVENT_CHG_END;
		break;
	case POWER_SUPPLY_STATUS_FULL:
		charge_status_event = SHBATTLOG_EVENT_CHG_COMP;
		break;
	case POWER_SUPPLY_STATUS_NOT_CHARGING:
		charge_status_event = SHBATTLOG_EVENT_CHG_ERROR;
		break;
	default:
		charge_status_event = SHBATTLOG_EVENT_NONE;
	}

	if(charge_status_event != SHBATTLOG_EVENT_NONE && charge_status_event != pre_charge_status_event) {
		SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
			"pre_charge_status_event = %d, charge_status_event = %d\n", pre_charge_status_event, charge_status_event);

		shbatt_api_battlog_event(charge_status_event);
		pre_charge_status_event = charge_status_event;
	}

	return SHBATT_RESULT_SUCCESS;
}

shbatt_result_t shbatt_api_battlog_charge_error(
	int			charge_error_event
){

	static int pre_charge_error_event = SHBATTLOG_EVENT_NONE;

	if(charge_error_event != SHBATTLOG_EVENT_NONE && charge_error_event != pre_charge_error_event) {
		SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
			"pre_charge_error_event = %d, charge_error_event = %d\n", pre_charge_error_event, charge_error_event);

		shbatt_api_battlog_event(charge_error_event);
		pre_charge_error_event = charge_error_event;
	}

	return SHBATT_RESULT_SUCCESS;
}

shbatt_result_t shbatt_api_battlog_jeita_status(
	int			jeita_cur_status
){

	static int jeita_pre_status = POWER_SUPPLY_HEALTH_UNKNOWN;

	if (jeita_cur_status  != jeita_pre_status) {
		SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
			"jeita_pre_status = %d,jeita_cur_status  = %d\n", jeita_pre_status , jeita_cur_status );

		switch (jeita_cur_status){
		case POWER_SUPPLY_HEALTH_OVERHEAT:
			shbatt_api_battlog_event(SHBATTLOG_EVENT_CHG_HOT_STOP_ST);
			break;
		case POWER_SUPPLY_HEALTH_COLD:
			shbatt_api_battlog_event(SHBATTLOG_EVENT_CHG_COLD_STOP_ST);
			break;
		case POWER_SUPPLY_HEALTH_WARM:
			shbatt_api_battlog_event(SHBATTLOG_EVENT_CHG_HOT_FAST_ST);
			break;
		case POWER_SUPPLY_HEALTH_COOL:
			shbatt_api_battlog_event(SHBATTLOG_EVENT_CHG_COLD_FAST_ST);
			break;
		case POWER_SUPPLY_HEALTH_GOOD:
			shbatt_api_battlog_event(SHBATTLOG_EVENT_CHG_FAST_ST);
			break;
		default:
			break;
		}
	}
	jeita_pre_status = jeita_cur_status;

	return SHBATT_RESULT_SUCCESS;
}

shbatt_result_t shbatt_api_battlog_capacity(
	int			cur_capacity
){
	static int pre_capacity = -1;
	static const shbattlog_event_num event_tbl[11] =
	{
		SHBATTLOG_EVENT_FGIC_EX0,
		SHBATTLOG_EVENT_FGIC_EX10,
		SHBATTLOG_EVENT_FGIC_EX20,
		SHBATTLOG_EVENT_FGIC_EX30,
		SHBATTLOG_EVENT_FGIC_EX40,
		SHBATTLOG_EVENT_FGIC_EX50,
		SHBATTLOG_EVENT_FGIC_EX60,
		SHBATTLOG_EVENT_FGIC_EX70,
		SHBATTLOG_EVENT_FGIC_EX80,
		SHBATTLOG_EVENT_FGIC_EX90,
		SHBATTLOG_EVENT_FGIC_EX100
	};

	if( cur_capacity < 0 || cur_capacity > 100 ){
		return SHBATT_RESULT_REJECTED;
	}

	if( pre_capacity != cur_capacity ){
		pr_debug("pre_capacity = %d cur_capacity  = %d\n", pre_capacity, cur_capacity );

		if(cur_capacity % 10 == 0)
		{
			pr_debug("event cur_cap  = %d tbl:%d\n", cur_capacity, event_tbl[cur_capacity/10] );
			shbatt_api_battlog_event(event_tbl[cur_capacity/10]);
		}
		pre_capacity = cur_capacity;
	}

	return SHBATT_RESULT_SUCCESS;
}

shbatt_result_t shbatt_api_battlog_usb_type(
	int			usb_type
){

	int usb_type_event = SHBATTLOG_EVENT_NONE;

	switch (usb_type) {
	case 0:
		usb_type_event = SHBATTLOG_EVENT_CHG_TYPE_SDP;
		break;
	case 2:
		usb_type_event = SHBATTLOG_EVENT_CHG_TYPE_DCP;
		break;
	case 3:
		usb_type_event = SHBATTLOG_EVENT_CHG_TYPE_CDP;
		break;
	default:
		usb_type_event = SHBATTLOG_EVENT_CHG_TYPE_OTHER;
	}

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
		"usb_type = %d, usb_type_event = %d\n", usb_type, usb_type_event);

	shbatt_api_battlog_event(usb_type_event);

	return SHBATT_RESULT_SUCCESS;
}

shbatt_result_t shbatt_api_get_battery_log_info(
	shbattlog_info_t*		bli_p
){
	int		ret;
	union power_supply_propval	val = {0,};
	struct power_supply*		batt_psy = NULL;
	struct power_supply*		bms_psy = NULL;
	struct qpnp_vadc_result		vadc_val;

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[S] %s()\n",__FUNCTION__);

	if(shbatt_task_is_initialized == false)
	{
		SHPWR_LOG( SHPWR_LOG_LEVEL_ERR, SHPWR_LOG_TYPE_BATT,
					"[E] %s() shbatt_task_is_initialized is false. \n", __FUNCTION__ );
		return SHBATT_RESULT_REJECTED;
	}
	batt_psy = power_supply_get_by_name("battery");
	if( batt_psy == NULL )
	{
		SHPWR_LOG( SHPWR_LOG_LEVEL_ERR, SHPWR_LOG_TYPE_BATT,
					"[E] %s() batt_psy is NULL.\n", __FUNCTION__ );
		return SHBATT_RESULT_REJECTED;
	}
	SHPWR_LOG( SHPWR_LOG_LEVEL_NOTICE,SHPWR_LOG_TYPE_BATT,
				"[P] %s() power_supply_get_by_name()\n",__FUNCTION__);

	bms_psy = power_supply_get_by_name("bms");
	if( bms_psy == NULL )
	{
		SHPWR_LOG( SHPWR_LOG_LEVEL_ERR, SHPWR_LOG_TYPE_BATT,
					"[E] %s() bms_psy is NULL.\n", __FUNCTION__ );
		return SHBATT_RESULT_REJECTED;
	}
	SHPWR_LOG( SHPWR_LOG_LEVEL_NOTICE,SHPWR_LOG_TYPE_BATT,
				"[P] %s() power_supply_get_by_name()\n",__FUNCTION__);

	ret = batt_psy->get_property(batt_psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val );
	if( ret < 0 )
	{
		SHPWR_LOG( SHPWR_LOG_LEVEL_ERR, SHPWR_LOG_TYPE_BATT,
					"[E] %s() ret:%d POWER_SUPPLY_PROP_VOLTAGE_NOW is failed.\n",__FUNCTION__, ret );
		return SHBATT_RESULT_FAIL;
	}
	bli_p->bat_vol = val.intval / 1000;
	SHPWR_LOG( SHPWR_LOG_LEVEL_NOTICE,SHPWR_LOG_TYPE_BATT,
				"[P] %s()val.intval:%d. bat_vol:%d.\n",__FUNCTION__,
				val.intval, bli_p->bat_vol );
	val.intval = 0;

	ret = batt_psy->get_property(batt_psy, POWER_SUPPLY_PROP_TEMP, &val );
	if( ret < 0 )
	{
		SHPWR_LOG( SHPWR_LOG_LEVEL_ERR, SHPWR_LOG_TYPE_BATT,
					"[E] %s() ret:%d POWER_SUPPLY_PROP_TEMP is failed.\n",__FUNCTION__, ret );
		return SHBATT_RESULT_FAIL;
	}
	bli_p->bat_temp = val.intval / 10;
	SHPWR_LOG( SHPWR_LOG_LEVEL_NOTICE,SHPWR_LOG_TYPE_BATT,
				"[P] %s()val.intval:%d. bat_temp:%d.\n",__FUNCTION__,
				val.intval, bli_p->bat_temp );
	val.intval = 0;

	ret = batt_psy->get_property(batt_psy, POWER_SUPPLY_PROP_CAPACITY, &val );
	if( ret < 0 )
	{
		SHPWR_LOG( SHPWR_LOG_LEVEL_ERR, SHPWR_LOG_TYPE_BATT,
					"[E] %s() ret:%d POWER_SUPPLY_PROP_CAPACITY is failed.\n",__FUNCTION__, ret );
		return SHBATT_RESULT_FAIL;
	}
	bli_p->vol_per = val.intval;
	SHPWR_LOG( SHPWR_LOG_LEVEL_NOTICE,SHPWR_LOG_TYPE_BATT,
				"[P] %s()val.intval:%d. vol_per:%d.\n",__FUNCTION__,
				val.intval, bli_p->vol_per );
	val.intval = 0;

	if (the_chip->pmi_vadc_dev) {
		ret = qpnp_vadc_read(the_chip->pmi_vadc_dev,USBIN,&vadc_val);
		if ( ret < 0 ) {
			SHPWR_LOG( SHPWR_LOG_LEVEL_ERR, SHPWR_LOG_TYPE_BATT,
						"[E] %s() ret:%d shbatt_vadc_channel_read() USBIN is failed.\n",__FUNCTION__, ret );
			return SHBATT_RESULT_FAIL;
		}
		bli_p->chg_vol = (int)vadc_val.physical / 1000;
		SHPWR_LOG( SHPWR_LOG_LEVEL_NOTICE,SHPWR_LOG_TYPE_BATT,
						"[P] %s()vadc_val.physical:%ld. chg_vol:%d.\n",__FUNCTION__,
						(long)vadc_val.physical, bli_p->chg_vol );
	} else {
		 SHPWR_LOG( SHPWR_LOG_LEVEL_ERR,SHPWR_LOG_TYPE_BATT,
			"[E] %s() pmi dev is not exist \n", __FUNCTION__ );

			return SHBATT_RESULT_REJECTED;
	}

	if (the_chip->pm_vadc_dev) {
		ret = qpnp_vadc_read(the_chip->pm_vadc_dev,P_MUX2_1_1,&vadc_val);
		if ( ret < 0 ) {
			SHPWR_LOG( SHPWR_LOG_LEVEL_ERR, SHPWR_LOG_TYPE_BATT,
						"[E] %s() ret:%d qpnp_vadc_read() P_MUX2_1_1 is failed.\n",__FUNCTION__, ret );
			return SHBATT_RESULT_FAIL;
	        }
		bli_p->cpu_temp = (int)vadc_val.physical;
		bli_p->chg_temp = (int)vadc_val.physical;
		SHPWR_LOG( SHPWR_LOG_LEVEL_NOTICE,SHPWR_LOG_TYPE_BATT,
						"[P] %s()vadc_val.physical:%ld. cpu_temp:%d. chg_temp:%d.\n",__FUNCTION__,
						(long)vadc_val.physical, bli_p->cpu_temp, bli_p->chg_temp );

		ret = qpnp_vadc_read(the_chip->pm_vadc_dev,DIE_TEMP,&vadc_val);
		if ( ret < 0 ) {
			SHPWR_LOG( SHPWR_LOG_LEVEL_ERR, SHPWR_LOG_TYPE_BATT,
						"[E] %s() ret:%d qpnp_vadc_read() DIE_TEMP is failed.\n",__FUNCTION__, ret );
			return SHBATT_RESULT_FAIL;
		}
		bli_p->pmic_temp = (int)vadc_val.physical / 1000;
		SHPWR_LOG( SHPWR_LOG_LEVEL_NOTICE,SHPWR_LOG_TYPE_BATT,
						"[P] %s()vadc_val.physical:%ld. pmic_temp:%d.\n",__FUNCTION__,
						(long)vadc_val.physical, bli_p->pmic_temp );

		ret = qpnp_vadc_read(the_chip->pm_vadc_dev,LR_MUX7_HW_ID,&vadc_val);
		if ( ret < 0 ) {
			SHPWR_LOG( SHPWR_LOG_LEVEL_ERR, SHPWR_LOG_TYPE_BATT,
						"[E] %s() ret:%d qpnp_vadc_read() LR_MUX7_HW_ID is failed.\n",__FUNCTION__, ret );
			return SHBATT_RESULT_FAIL;
		}
		bli_p->pa_temp = (int)vadc_val.physical;
		SHPWR_LOG( SHPWR_LOG_LEVEL_NOTICE,SHPWR_LOG_TYPE_BATT,
						"[P] %s()vadc_val.physical:%ld. pa_temp:%d.\n",__FUNCTION__,
						(long)vadc_val.physical, bli_p->pa_temp );

		ret = qpnp_vadc_read(the_chip->pm_vadc_dev,P_MUX4_1_1,&vadc_val);
		if ( ret < 0 ) {
			SHPWR_LOG( SHPWR_LOG_LEVEL_ERR, SHPWR_LOG_TYPE_BATT,
						"[E] %s() ret:%d qpnp_vadc_read() P_MUX4_1_1 is failed.\n",__FUNCTION__, ret );
			return SHBATT_RESULT_FAIL;
		}
		bli_p->lcd_temp = (int)vadc_val.physical;
		SHPWR_LOG( SHPWR_LOG_LEVEL_NOTICE,SHPWR_LOG_TYPE_BATT,
						"[P] %s()vadc_val.physical:%ld. lcd_temp:%d.\n",__FUNCTION__,
						(long)vadc_val.physical, bli_p->lcd_temp );
	} else {
		SHPWR_LOG( SHPWR_LOG_LEVEL_ERR,SHPWR_LOG_TYPE_BATT,
			"[E] %s() PM dev is not exist \n", __FUNCTION__ );

//		return SHBATT_RESULT_REJECTED;
	}

	val.intval = 0;

	ret = batt_psy->get_property(batt_psy, POWER_SUPPLY_PROP_CURRENT_NOW, &val );
	if( ret < 0 )
	{
		SHPWR_LOG( SHPWR_LOG_LEVEL_ERR, SHPWR_LOG_TYPE_BATT,
					"[E] %s() ret:%d POWER_SUPPLY_PROP_CURRENT_NOW is failed.\n",__FUNCTION__, ret );
		return SHBATT_RESULT_FAIL;
	}
	bli_p->latest_cur = -val.intval / 1000;
	SHPWR_LOG( SHPWR_LOG_LEVEL_NOTICE,SHPWR_LOG_TYPE_BATT,
				"[P] %s()val.intval:%d. latest_cur:%d.\n",__FUNCTION__,
				-val.intval, bli_p->latest_cur );

	val.intval = 0;

//	ret = bms_psy->get_property(bms_psy, POWER_SUPPLY_PROP_CURRENT_AVG, &val );
//	if( ret < 0 )
//	{
//		SHPWR_LOG( SHPWR_LOG_LEVEL_ERR, SHPWR_LOG_TYPE_BATT,
//					"[E] %s() ret:%d POWER_SUPPLY_PROP_CURRENT_AVG is failed.\n",__FUNCTION__, ret );
//		return SHBATT_RESULT_FAIL;
//	}
//	bli_p->avg_cur = -val.intval / 1000;
//	SHPWR_LOG( SHPWR_LOG_LEVEL_NOTICE,SHPWR_LOG_TYPE_BATT,
//				"[P] %s()val.intval:%d. avg_cur:%d.\n",__FUNCTION__,
//				-val.intval, bli_p->avg_cur );
	bli_p->avg_cur = 0;

	val.intval = 0;

	ret = batt_psy->get_property(batt_psy, POWER_SUPPLY_PROP_INPUT_CURRENT_NOW, &val );
	if( ret < 0 )
	{
		SHPWR_LOG( SHPWR_LOG_LEVEL_ERR, SHPWR_LOG_TYPE_BATT,
					"[E] %s() ret:%d POWER_SUPPLY_PROP_INPUT_CURRENT_NOW is failed.\n",__FUNCTION__, ret );
		return SHBATT_RESULT_FAIL;
	}
	bli_p->chg_cur = val.intval / 1000;
	SHPWR_LOG( SHPWR_LOG_LEVEL_NOTICE,SHPWR_LOG_TYPE_BATT,
				"[P] %s()val.intval:%d. chg_cur:%d.\n",__FUNCTION__,
				val.intval, bli_p->chg_cur );
	val.intval = 0;

	bli_p->cam_temp = 0;
	bli_p->cur_dep_per = shbatt_cur_depleted_val;
	bli_p->avg_dep_per = shbatt_avr_depleted_val;

//	if (bli_p->event_num == SHBATTLOG_EVENT_NONE)	// SHBATTLOG_EVENT_BATT_REPORT_NORM or SHBATTLOG_EVENT_BATT_REPORT_CHG
//		sh_dump_regs();

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[E] %s()\n",__FUNCTION__);

	return SHBATT_RESULT_SUCCESS;
}

static shbatt_result_t shbatt_seq_battlog_event(
	int		evt
) {
	shbattlog_info_t	shterm_bli;

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[S] %s()\n",__FUNCTION__);

	memset(&shterm_bli, 0, sizeof(shterm_bli));

    shterm_bli.event_num = evt;

    switch( evt )
    {
    case SHBATTLOG_EVENT_CHG_INSERT_USB:
        if(shbatt_check_no_motion()) {
            shterm_bli.event_num = SHBATTLOG_EVENT_CHG_INSERT_USB_NOMOTION;
        }
        break;
    case SHBATTLOG_EVENT_CHG_REMOVE_USB:
        if(shbatt_check_no_motion()) {
            shterm_bli.event_num = SHBATTLOG_EVENT_CHG_REMOVE_USB_NOMOTION;
        }
        break;
    case SHBATTLOG_EVENT_CHG_PUT_CRADLE:
        if(shbatt_check_no_motion()) {
            shterm_bli.event_num = SHBATTLOG_EVENT_CHG_PUT_CRADLE_NOMOTION;
        }
        break;
    case SHBATTLOG_EVENT_CHG_REMOVE_CRADLE:
        if(shbatt_check_no_motion()) {
            shterm_bli.event_num = SHBATTLOG_EVENT_CHG_REMOVE_CRADLE_NOMOTION;
        }
        break;
    default:
        break;
    }

	if( shbatt_api_get_battery_log_info(&shterm_bli) != SHBATT_RESULT_SUCCESS )
	{
		SHPWR_LOG( SHPWR_LOG_LEVEL_ERR,SHPWR_LOG_TYPE_BATT,
				"[P] %s() event:%d. shbatt_api_get_battery_log_info() failed.\n", __FUNCTION__,
				shterm_bli.event_num );
	}

	shterm_k_set_event(&shterm_bli);

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[E] %s()\n",__FUNCTION__);

	return SHBATT_RESULT_SUCCESS;
}

static bool shbatt_check_no_motion(void)
{
    bool ret = false;

#ifdef CONFIG_SHUB_ML630Q790
#if 0
    struct shub_input_acc_info info;
    static int pre_nX = 0;
    static int pre_nY = 0;
    static int pre_nZ = 0;
    unsigned int sub_nX, sub_nY, sub_nZ;

    SHBATT_TRACE("[S] %s \n",__FUNCTION__);

    memset(&info, 0, sizeof(struct shub_input_acc_info));

    if(shub_api_get_acc_info(&info) != 0) {
        SHPWR_LOG( SHPWR_LOG_LEVEL_ERR,SHPWR_LOG_TYPE_BATT,
            "[E] %s(): shub_api_get_face_check_info failed.\n",__FUNCTION__);
        return false;
    }

    if(info.nStat != 0) {
        sub_nX = abs(pre_nX - info.nX);
        sub_nY = abs(pre_nY - info.nY);
        sub_nZ = abs(pre_nZ - info.nZ);

        SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
            "pre_nX=%d, pre_nY=%d, pre_nZ=%d\n",
            pre_nX, pre_nY, pre_nZ);
        SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
            "last_nX=%d, last_nX=%d, last_nX=%d\n",
            info.nX, info.nY, info.nZ);
        SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
            "sub_nX=%d, sub_nY=%d, sub_nZ=%d\n",
            sub_nX, sub_nY, sub_nZ);

        if(sub_nX < no_motion_range &&
           sub_nY < no_motion_range &&
           sub_nZ < no_motion_range) {
            SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT, "no motion\n");
            ret = true;
        } else {
            SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT, "motion\n");
            ret = false;
        }
    } else {
        SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT, "skip\n");
        ret = false;
    }

    pre_nX = info.nX;
    pre_nY = info.nY;
    pre_nZ = info.nZ;
#endif
    SHBATT_TRACE("[E] %s \n",__FUNCTION__);
#endif /* CONFIG_SHUB_ML630Q790 */
    return ret;
}
#endif /* CONFIG_SHARP_SHTERM */

/*+-----------------------------------------------------------------------------+*/
/*| @ PLATFORM DRIVER MODULE CODE AREA :                                        |*/
/*+-----------------------------------------------------------------------------+*/
static int shbatt_drv_open(
	struct inode*				in_p,
	struct file*				fi_p
){
	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[S] %s()\n", __FUNCTION__);
	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[E] %s()\n", __FUNCTION__ );
	return 0;
}

static int shbatt_drv_release(
	struct inode*				in_p,
	struct file*				fi_p
){
	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[S] %s()\n", __FUNCTION__);
	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[E] %s()\n", __FUNCTION__ );
	return 0;
}

static unsigned int shbatt_drv_poll(
	struct file*				fi_p,
	poll_table*					wait_p
){
	unsigned					int mask = 0;

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[S] %s()\n", __FUNCTION__);

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[E] %s()\n", __FUNCTION__ );

	return mask;
}

static long shbatt_drv_ioctl(
	struct file*				fi_p,
	unsigned int				cmd,
	unsigned long				arg
){
	int							ret = -EPERM;

	SHBATT_TRACE("[S] %s() cmd=0x%x\n",__FUNCTION__,cmd);

	SHBATT_TRACE("[E] %s() ret=%d \n",__FUNCTION__,ret);

	return ret;
}

static int shbatt_drv_probe(
	struct platform_device*		dev_p
){
	int rc = 0;
	static struct shbatt_chip *chip;
	struct qpnp_vadc_chip *pm_vadc_dev = NULL;
	struct qpnp_vadc_chip *pmi_vadc_dev = NULL;

	SHBATT_TRACE("[S] %s \n",__FUNCTION__);

	if (of_find_property(dev_p->dev.of_node, "qcom,shbatt-pm-vadc", NULL)) {
		pm_vadc_dev = qpnp_get_vadc(&dev_p->dev, "shbatt-pm");
		if (IS_ERR(pm_vadc_dev)) {
		rc = PTR_ERR(pm_vadc_dev);
		if (rc != -EPROBE_DEFER)
			SHPWR_LOG( SHPWR_LOG_LEVEL_ERR,SHPWR_LOG_TYPE_BATT,
					"[E] %s() Couldn't get pm vadc rc =%d.\n", __FUNCTION__ ,rc );
			return rc;
		}
	}

	if (of_find_property(dev_p->dev.of_node, "qcom,shbatt-pmi-vadc", NULL)) {
		pmi_vadc_dev = qpnp_get_vadc(&dev_p->dev, "shbatt-pmi");
		if (IS_ERR(pmi_vadc_dev)) {
		rc = PTR_ERR(pmi_vadc_dev);
		if (rc != -EPROBE_DEFER)
			SHPWR_LOG( SHPWR_LOG_LEVEL_ERR,SHPWR_LOG_TYPE_BATT,
					"[E] %s() Couldn't get pmi vadc rc =%d.\n", __FUNCTION__ ,rc );
			return rc;
		}
	}

	chip = devm_kzalloc(&dev_p->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip) {
		dev_err(&dev_p->dev, "Unable to allocate memory\n");
		return -ENOMEM;
	}

	chip->pm_vadc_dev = pm_vadc_dev;
	chip->pmi_vadc_dev = pmi_vadc_dev;
	the_chip = chip;

	if(shbatt_drv_create_device() < 0)
	{
		SHBATT_ERROR("%s : create device failed.\n",__FUNCTION__);
		return -EPERM;
	}

/*
 * If this is not comment out, the debugboard can
 * not boot normally. This is seems related
 * to share memeory
 */
	if (1) {
		shbatt_task_is_initialized = true;
	}

	SHBATT_TRACE("[E] %s \n",__FUNCTION__);

	return 0;
}

static int shbatt_drv_remove(
	struct platform_device*		dev_p
){
	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[S] %s()\n", __FUNCTION__);

	the_chip = NULL;

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[E] %s()\n", __FUNCTION__ );
	return 0;
}

static void shbatt_drv_shutdown(
	struct platform_device*		dev_p
){
	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[S] %s()\n", __FUNCTION__);

	shbatt_task_is_initialized = false;

	SHPWR_LOG( SHPWR_LOG_LEVEL_DEBUG,SHPWR_LOG_TYPE_BATT,
				"[E] %s()\n", __FUNCTION__ );
}

static int shbatt_drv_resume(
	struct platform_device*		dev_p
){
	SHBATT_TRACE("[S] %s \n",__FUNCTION__);

	SHBATT_TRACE("[E] %s \n",__FUNCTION__);

	return 0;
}

static int shbatt_drv_suspend(
	struct platform_device*		dev_p,
	pm_message_t				state
){
	SHBATT_TRACE("[S] %s \n",__FUNCTION__);

	SHBATT_TRACE("[E] %s \n",__FUNCTION__);
	return 0;

}

static int __init shbatt_drv_module_init( void )
{
	SHBATT_TRACE( "[S] %s \n", __FUNCTION__ );

	shbatt_task_workqueue_p = create_singlethread_workqueue("shbatt_task");

	mutex_init(&shbatt_task_lock);

	spin_lock_init(&shbatt_pkt_lock);

	wake_lock_init( &shbatt_wake_lock, WAKE_LOCK_SUSPEND, "shbatt_wake" );

	atomic_set( &shbatt_wake_lock_num, 0 );

	platform_driver_register( &shbatt_platform_driver );

	/* wake_lock */
	memset( &shbatt_lock_time, 0x00, sizeof(shbatt_lock_time) );
	memset( &shbatt_unlock_time, 0x00, sizeof(shbatt_unlock_time) );
	memset( &shbatt_lock_func, 0x00, sizeof(shbatt_lock_func) );

	SHBATT_TRACE("[E] %s \n",__FUNCTION__);

	return 0;
}

static void __exit shbatt_drv_module_exit( void )
{

	SHBATT_TRACE("[S] %s \n",__FUNCTION__);

	platform_driver_unregister(&shbatt_platform_driver);

	SHBATT_TRACE("[E] %s \n",__FUNCTION__);
}

bool is_shbatt_task_initialized( void ) {
	return shbatt_task_is_initialized;
}

module_init(shbatt_drv_module_init);
module_exit(shbatt_drv_module_exit);

MODULE_DESCRIPTION("SH Battery Driver");
MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("SHARP CORPORATION");
MODULE_VERSION("1.0");
/*+-----------------------------------------------------------------------------+*/
/*| @ THIS FILE END :                                                           |*/
/*+-----------------------------------------------------------------------------+*/
