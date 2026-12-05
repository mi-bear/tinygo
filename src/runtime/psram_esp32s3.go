//go:build esp32s3 && machine.psram

// Parts of the ESP32-S3 PSRAM support that do not depend on the PSRAM
// interface. The Octal driver is in psram_esp32s3_octal.go.
//
// Address map (esp-idf soc/ext_mem_defs.h; verified on hardware while
// bringing up the Octal driver):
//
//	0x600C5000  MMU table, 512 x 32-bit entries, one per 64KB page.
//	            A SINGLE table shared by IBUS (0x42000000 window) and DBUS
//	            (0x3C000000 window), indexed by linear address:
//	            entry = (vaddr & SOC_MMU_LINEAR_ADDR_MASK 0x1FFFFFF) >> 16.
//	            There is no ICache/DCache half-split: 0x3C800000 and
//	            0x42800000 both decode to entry 128.
//	            Entry format: bits[13:0] physical page number, bit 14 =
//	            invalid (SOC_MMU_INVALID), bit 15 = target type, 0 = flash,
//	            1 = PSRAM (SOC_MMU_ACCESS_SPIRAM).
//
//	Flash XIP takes the low entries: IROM starts at entry 0, DROM follows
//	after it, and machine.Flash follows DROM (esp32s3.S, targets/esp32s3.ld).
//	PSRAM lives in the upper half of the DBUS window (0x3D000000, entries
//	256-511; targets/esp32s3.ld), disjoint from all flash entries.
//
//	The IROM/DROM boundary is variable, since it follows the size of
//	.text. The PSRAM window sits above it either way: the boundary can
//	only move down, never above 0x3D000000, so the vaddr this driver passes
//	to romCacheDbusMMUSet always stays inside whatever DROM range
//	Cache_Set_IDROM_MMU_Size left behind.
//
//	DCache (data cache) is the L1/L2 cache in front of the DBUS window.
//	It is disabled (ROM Cache_Disable_DCache, which also invalidates all
//	tag memory) while MMU entries are modified and re-enabled after, so
//	that no stale cache lines survive the remap.
package runtime

import (
	"device/esp"
)

// Cache ROM functions, see esp32s3/rom/cache.h.

//export Cache_Dbus_MMU_Set
func romCacheDbusMMUSet(extRam uint32, vaddr uint32, paddr uint32, psize uint32, num uint32, fixed uint32) int32

// Cache_Disable_DCache / Cache_Enable_DCache: the documented-safe pairing
// around an MMU change (Cache_Disable_DCache also invalidates all DCache
// tag memory). Cache_Suspend_DCache/Resume, the alternative pairing, is
// explicitly documented as unsafe to use while changing the MMU.

//export Cache_Disable_DCache
func romCacheDisableDCache() uint32

//export Cache_Enable_DCache
func romCacheEnableDCache(autoload uint32)

//export rom_spi_flash_disable_cache
func romSpiFlashDisableCache(cpuid uint32, savedState *uint32)

//export rom_spi_flash_restore_cache
func romSpiFlashRestoreCache(cpuid uint32, savedState uint32)

// SPI0/SPI1 SMEM/FMEM clock divider for a fixed 40 MHz speed.
// SCLK = source/(N+1), H=((N+1)/2)-1, L=N.
const (
	spiClkCntN = 1
	spiClkCntH = 0
	spiClkCntL = 1
)

// powerUpMSPI enables the SPI0/SPI1 peripheral clock, clears their resets and
// keeps the MMU table powered.
func powerUpMSPI() {
	esp.SYSTEM.SetPERIP_CLK_EN0_SPI01_CLK_EN(1)
	esp.SYSTEM.SetPERIP_RST_EN0_SPI01_RST(0)
	esp.EXTMEM.SetCACHE_MMU_POWER_CTRL_CACHE_MMU_MEM_FORCE_ON(1)
	esp.EXTMEM.SetCACHE_MMU_POWER_CTRL_CACHE_MMU_MEM_FORCE_PU(1)
}

// setPSRAMClockDivider sets SPI0's SRAM (PSRAM) clock and SPI1's FMEM (flash)
// clock divider. SCLK = source/(N+1), H=((N+1)/2)-1, L=N.
//
// WARNING: this writes to SPI1.CLOCK as well, not just to the SRAM clock. During
// PSRAM bring-up and timing calibration this is intentional (SPI1 drives PSRAM
// command sequences); any caller that only wants to touch the SRAM clock must use
// the individual SPI0.SetSRAM_CLK_* calls directly.
//
// Lives in IRAM: calibratePSRAMTiming calls this with flash cache disabled,
// so the code itself can't be fetched from flash-mapped memory at that point.
//
//go:section .iram
func setPSRAMClockDivider(n, h, l uint32) {
	esp.SPI0.SetSRAM_CLK_SCLK_EQU_SYSCLK(0)
	esp.SPI0.SetSRAM_CLK_SCLKCNT_N(n)
	esp.SPI0.SetSRAM_CLK_SCLKCNT_H(h)
	esp.SPI0.SetSRAM_CLK_SCLKCNT_L(l)
	esp.SPI1.SetCLOCK_CLK_EQU_SYSCLK(0)
	esp.SPI1.SetCLOCK_CLKCNT_N(n)
	esp.SPI1.SetCLOCK_CLKCNT_H(h)
	esp.SPI1.SetCLOCK_CLKCNT_L(l)
}

const mmuAccessSpiram = 0x8000 // SOC_MMU_TYPE / SOC_MMU_ACCESS_SPIRAM: routes entry to PSRAM instead of flash.
