/* include/sharp/shub_driver.h  (Shub Driver)
 *
 * Copyright (C) 2014 SHARP CORPORATION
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

#ifndef SHUB_DRIVER_H
#define SHUB_DRIVER_H

/* ------------------------------------------------------------------------- */
/* TYPES                                                                     */
/* ------------------------------------------------------------------------- */

/* ------------------------------------------------------------------------- */
/* STRUCT                                                                    */
/* ------------------------------------------------------------------------- */
// SHMDS_HUB_3201_01 add S
struct shub_input_acc_info {
    uint8_t nStat;
    int32_t nX;
    int32_t nY;
    int32_t nZ;
    int32_t nPrd;
    uint8_t nLpm;
};
// SHMDS_HUB_3201_01 add E

/* ------------------------------------------------------------------------- */
/* PROTOTYPES                                                                */
/* ------------------------------------------------------------------------- */
int shub_api_get_acc_info(struct shub_input_acc_info *info);  /* SHMDS_HUB_3201_01 add */

#endif /* SHUB_DRIVER_H */
