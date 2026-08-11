/*
 *   This file is part of libn3ds
 *   Copyright (C) 2024 derrek, profi200
 *
 *   This program is free software: you can redistribute it and/or modify
 *   it under the terms of the GNU General Public License as published by
 *   the Free Software Foundation, either version 3 of the License, or
 *   (at your option) any later version.
 *
 *   This program is distributed in the hope that it will be useful,
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *   GNU General Public License for more details.
 *
 *   You should have received a copy of the GNU General Public License
 *   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <string.h>
#include "types.h"
#include "arm9/drivers/lgy9.h"
#include "drivers/lgy_common.h"
#include "error_codes.h"
#include "mem_map.h"
#include "memory.h"
#include "drivers/cache.h"
#include "arm9/lgy7_code.h"
#include "fsutil.h"
#include "debug.h"
#include "drivers/sha.h"
#include "util.h"


static u32 g_saveSize = 0;
static u32 g_saveHash[8] = {0};
static char g_savePath[512] = {0};
// Stage-5 V5.1 runtime target for ARM7 vector slot 0x14.
// 0x00000128 keeps normal BIOS IRQ behavior if no handler can be placed.
static u32 g_stage5IrqHandlerAddr = 0x00000128u;



static void setupBiosOverlay(bool directBoot)
{
	/*
	 * Persistent ARM7 vector-overlay research PoC.
	 *
	 * Normal open_agb_firm installs a small bootstrap in ARM7_CODE and later
	 * disables that overlay from _gba_boot before handing execution to the
	 * normal GBA boot path.
	 *
	 * This experiment instead leaves ARM7_CODE active and fills all eight
	 * vector words with the original GBA BIOS vector table. Therefore the
	 * overlay should be logically transparent: Reset, SWI, IRQ, etc. still
	 * branch to the same BIOS handlers as on an unmodified GBA.
	 *
	 * IRQ now takes an explicit pre-BIOS indirection through vector slot 0x14.
	 * Slot 0x14 points to the runtime-selected Stage-5 V5.1 handler in the
	 * GBA ROM window. Normal IRQs chain to the BIOS; L+Select enters
	 * real GBA STOP and R+Select is configured as the wake source.
	 */
	(void)directBoot;

	const u32 biosVectors[8] =
	{
		0xEA000018u, // 0x00 Reset.
		0xEA000004u, // 0x04 Undefined instruction.
		0xEA00004Cu, // 0x08 SWI/SVC.
		0xEA000002u, // 0x0C Prefetch abort.
		0xEA000001u, // 0x10 Data abort.
		g_stage5IrqHandlerAddr, // 0x14 Runtime Stage-5 V5.1 handler target.
		0xE51FF00Cu, // 0x18 IRQ: ldr pc, [pc, #-0x0C] -> word at 0x14.
		0xE59FD1A0u  // 0x1C FIQ.
	};

	copy32((u32*)getLgy9Regs()->a7_vector, biosVectors, 32);

	// V5.1 fail-safe: never retain a ROM-specific address for a later launch.
	g_stage5IrqHandlerAddr = 0x00000128u;

}

static u32 setupSaveType(const u32 saveType)
{
	Lgy9 *const lgy9 = getLgy9Regs();
	lgy9->gba_save_type = saveType & SAVE_TYPE_MASK;

	// Calculate the save size. The upper 16 bits of the save type is the override size log2 or 0.
	// This is useful when we patch games like Boktai from EEPROM to flash save for RTC support.
	static const u8 sizeShiftLut[16] = {9, 9, 13, 13, 16, 16, 16, 16, 16, 16, 17, 17, 17, 17, 15, 0};
	const u32 sizeOverride = saveType>>16;
	const u32 sizeShift = (sizeOverride > 0 && sizeOverride < 18 ? sizeOverride : sizeShiftLut[saveType & SAVE_TYPE_MASK]);
	const u32 saveSize = BIT(sizeShift) & ~BIT(0);
	g_saveSize = saveSize;

	// Flash chip erase, flash sector erase, flash program, EEPROM write.
	static const u32 saveTm512k4k[4] = {0x27C886, 0x8CE35, 0x184, 0x31170}; // Timing 512k/4k.
	static const u32 saveTm1m64k[4] = {0x17D43E, 0x26206, 0x86, 0x2DD13};   // Timing 1m/64k.
	const u32 *saveTm = saveTm512k4k;
	if(saveType == SAVE_TYPE_EEPROM_64k ||
	   saveType == SAVE_TYPE_EEPROM_64k_2 ||
	   (saveType >= SAVE_TYPE_FLASH_1m_MRX_RTC && saveType <= SAVE_TYPE_FLASH_1m_SNO))
	{
		saveTm = saveTm1m64k;
	}
	copy32((u32*)lgy9->gba_save_timing, saveTm, 16);

	return saveSize;
}

Result LGY_prepareGbaMode(bool directBoot, const u32 saveType, const char *const savePath)
{
	getLgy9Regs()->mode = LGY_MODE_AGB;

	setupBiosOverlay(directBoot);
	const u32 saveSize = setupSaveType(saveType);
	safeStrcpy(g_savePath, savePath, 512);

	Result res = RES_OK;
	if(saveSize != 0)
	{
		res = fsQuickRead(savePath, (void*)LGY9_SAVE_LOC, saveSize);
		if(res == RES_FR_NO_FILE)
		{
			// Ignore a missing save file and fill the save with 0xFFs.
			res = RES_OK;
			clear32((u32*)LGY9_SAVE_LOC, 0xFFFFFFFFu, saveSize);
		}

		// Hash the savegame so it's only backed up when changed.
		// Then flush the savegame region.
		sha((u32*)LGY9_SAVE_LOC, saveSize, g_saveHash, SHA_IN_BIG | SHA_256_MODE, SHA_OUT_BIG);
		flushDCacheRange((void*)LGY9_SAVE_LOC, saveSize);
	}

	return res;
}

Result LGY_setGbaIrqHandlerAddress(const u32 gbaAddr)
{
	// 0x00000128 means transparent fallback to the original BIOS IRQ path.
	if(gbaAddr != 0x00000128u)
	{
		if(gbaAddr < 0x08000000u || gbaAddr >= 0x0A000000u || (gbaAddr & 3u) != 0)
		{
			g_stage5IrqHandlerAddr = 0x00000128u;
			return RES_INVALID_ARG;
		}
	}

	g_stage5IrqHandlerAddr = gbaAddr;
	return RES_OK;
}

Result LGY_setGbaRtc(const GbaRtc rtc)
{
	// Set base time and date.
	Lgy9 *const lgy9 = getLgy9Regs();
	lgy9->gba_rtc_bcd_time = rtc.time;
	lgy9->gba_rtc_bcd_date = rtc.date;

	//while(lgy9->gba_rtc_cnt & LGY9_RTC_CNT_BUSY);
	//lgy9->gba_rtc_cnt = 0; // Legacy P9 does this. Useless?
	lgy9->gba_rtc_toffset = LGY9_RTC_TOFFS_24H; // Time offset 0 and 24h format.
	lgy9->gba_rtc_doffset = 0;                  // Date offset 0.
	lgy9->gba_rtc_cnt = LGY9_RTC_CNT_WR;
	while(lgy9->gba_rtc_cnt & LGY9_RTC_CNT_BUSY);

	if(lgy9->gba_rtc_cnt & LGY9_RTC_CNT_WR_ERR)
	{
		return RES_GBA_RTC_ERR;
	}
	else
	{
		return RES_OK;
	}
}

Result LGY_getGbaRtc(GbaRtc *const out)
{
	Lgy9 *const lgy9 = getLgy9Regs();
	//while(lgy9->gba_rtc_cnt & LGY9_RTC_CNT_BUSY);
	//lgy9->gba_rtc_cnt = 0; // Legacy P9 does this. Useless?
	lgy9->gba_rtc_cnt = LGY9_RTC_CNT_RD;
	while(lgy9->gba_rtc_cnt & LGY9_RTC_CNT_BUSY);

	if((lgy9->gba_rtc_cnt & LGY9_RTC_CNT_WR_ERR) == 0u)
	{
		out->time = lgy9->gba_rtc_bcd_time;
		out->date = lgy9->gba_rtc_bcd_date;

		return RES_OK;
	}

	return RES_GBA_RTC_ERR;
}

/*#include "arm9/hardware/timer.h"
void LGY_gbaReset(void)
{
	// Hook the SVC vector for 17 ms and hope it jumps to the
	// BIOS reset function skipping the "POSTFLG" check.
	Lgy9 *const lgy9 = getLgy9Regs();
	lgy9->a7_vector[2] = 0xEA00001F; // SVC_vector: b 0x8C @ resetHandler
	TIMER_sleepMs(17); // Wait 17 ms.
	// Restore vector.
	lgy9->a7_vector[2] = 0xEA00004C; // SVC_vector: b 0x140 @ svcHandler
}*/

Result LGY_backupGbaSave(void)
{
	Result res = RES_OK;
	const u32 saveSize = g_saveSize;
	if(saveSize != 0)
	{
		// Map savegame region to ARM9 side.
		Lgy9 *const lgy9 = getLgy9Regs();
		lgy9->gba_save_map = LGY9_SAVE_MAP_9;

		// Make sure there is no stale data in the cache.
		invalidateDCacheRange((void*)LGY9_SAVE_LOC, saveSize);

		u32 newHash[8];
		sha((u32*)LGY9_SAVE_LOC, saveSize, newHash, SHA_IN_BIG | SHA_256_MODE, SHA_OUT_BIG);
		if(memcmp(g_saveHash, newHash, 32) != 0) // Backup save if changed.
		{
			// Update hash.
			memcpy(g_saveHash, newHash, 32);

			res = fsQuickWrite(g_savePath, (void*)LGY9_SAVE_LOC, saveSize);
		}

		// Map savegame region back to ARM7 side.
		lgy9->gba_save_map = LGY9_SAVE_MAP_7;
	}

	return res;
}