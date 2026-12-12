//go:build esp32s3 && machine.psram && machine.psram_quad

// Quad SPI PSRAM support for ESP32-S3 (e.g. the M5Stack CoreS3, which has an
// external 8MB Quad PSRAM chip). Quad PSRAM shares the flash data, clock and
// WP/HD pins and has its own select line, CS1 on GPIO26. The order and values
// follow ESP-IDF v5.3 components/esp_psram/esp32s3/esp_psram_impl_quad.c.
//
// The PSRAM runs at 40 MHz. ESP-IDF tunes the Quad PSRAM timing only above
// 80 MHz (MSPI_TIMING_PSRAM_NEEDS_TUNING in
// esp_mspi/mspi_timing_tuning/port/esp32s3/mspi_timing_tuning_configs.h),
// so this driver does no tuning.
//
// The PSRAM commands are sent with SPI1 through the ROM functions that
// ESP-IDF uses (esp_rom_spi_cmd_config, esp_rom_spi_cmd_start).
package runtime

import (
	"device/esp"
	"unsafe"
)

// PSRAM chip commands and ID fields (esp_psram_impl_quad.c).
const (
	quadCmdExitQPI   = 0xF5
	quadCmdReadID    = 0x9F
	quadCmdResetEn   = 0x66
	quadCmdReset     = 0x99
	quadCmdEnterQPI  = 0x35
	quadCmdReadQuad  = 0xEB
	quadCmdWriteQuad = 0x38

	quadCmdBits       = 8
	quadAddrBits      = 24
	quadIDBits        = 24
	quadEIDBits       = 48
	quadReadQuadDummy = 6 // PSRAM_FAST_READ_QUAD_DUMMY

	quadKnownGoodDie = 0x5D // PSRAM_ID_KGD
	quadEID64MbitTry = 0x26 // PSRAM_IS_64MBIT_TRIAL
	// eid_47_16 of an APS3204 chip in 2T mode, which has 8MB but only 4MB
	// can be used (s_check_aps3204_2tmode).
	quadEIDAPS32042T = 0x8a445
)

const (
	quadCS1Pin = 26 // SPI_CS1_GPIO_NUM
	quadWPPin  = 28 // SPI_WP_GPIO_NUM

	romSPIModeQIO    = 0 // ESP_ROM_SPIFLASH_QIO_MODE
	romSPIModeSlowRd = 5 // ESP_ROM_SPIFLASH_SLOWRD_MODE

	mspiSPI1   = 1
	mspiCS1Sel = 1 << 1 // SPI_MEM_CS1_DIS_M: select CS1 (PSRAM) for a command
)

// romSPICmd mirrors esp_rom_spi_cmd_t from esp32s3/rom/opi_flash.h.
type romSPICmd struct {
	cmd          uint16
	cmdBitLen    uint16
	addr         *uint32
	addrBitLen   uint32
	txData       *uint32
	txDataBitLen uint32
	rxData       *uint32
	rxDataBitLen uint32
	dummyBitLen  uint32
}

//export esp_rom_spi_cmd_config
func romSPICmdConfig(spiNum uint32, cmd *romSPICmd)

//export esp_rom_spi_cmd_start
func romSPICmdStart(spiNum uint32, rxBuf *byte, rxLen uint16, csMask uint8, isWriteErase bool)

//export esp_rom_spi_set_op_mode
func romSPISetOpMode(spiNum uint32, mode uint32)

//export esp_rom_spiflash_select_qio_pins
func romSPIFlashSelectQIOPins(wpPin uint8, spiConfig uint32)

//export ets_efuse_get_spiconfig
func romEfuseFlashPins() uint32

// The command, its address and the received bits are static: initPSRAM runs
// before the heap is set up, and a pointer passed to a ROM function would
// otherwise make them escape to the heap.
var (
	quadCmd  romSPICmd
	quadAddr uint32
	quadRx   uint64
)

// initPSRAM maps the Quad PSRAM at _psram_start.
func initPSRAM() string {
	// esp_psram_impl_quad.c reads the WP pin from eFuse when the flash
	// does not use the default pins. Boards like that are not supported.
	if romEfuseFlashPins() != 0 {
		return "flash does not use the default pins"
	}

	powerUpMSPI()

	// CS1: function 0 is the SPICS1 signal (soc/io_mux_reg.h FUNC_SPICS1_SPICS1).
	// The ROM sets up WP and HD for Quad I/O (psram_gpio_config).
	esp.IO_MUX.SetGPIO_MCU_SEL(26, 0)
	romSPIFlashSelectQIOPins(quadWPPin, 0)

	// SPI0 and SPI1 share these select timing registers for PSRAM
	// (psram_set_cs_timing).
	esp.SPI0.SetSPI_SMEM_AC_SPI_SMEM_CS_HOLD_TIME(0)
	esp.SPI0.SetSPI_SMEM_AC_SPI_SMEM_CS_SETUP_TIME(0)
	esp.SPI0.SetSPI_SMEM_AC_SPI_SMEM_CS_HOLD(1)
	esp.SPI0.SetSPI_SMEM_AC_SPI_SMEM_CS_SETUP(1)

	setPSRAMClockDivider(spiClkCntN, spiClkCntH, spiClkCntL)

	// The PSRAM keeps its power over a restart and may still be in QPI mode.
	quadCommand(true, quadCmdExitQPI, 0, 0)

	// Some 16Mbit chips answer wrong the first time.
	id := uint32(quadCommand(false, quadCmdReadID, quadAddrBits, quadIDBits))
	if byte(id>>8) != quadKnownGoodDie {
		id = uint32(quadCommand(false, quadCmdReadID, quadAddrBits, quadIDBits))
		if byte(id>>8) != quadKnownGoodDie {
			return "no PSRAM found"
		}
	}
	chipSize := quadChipSize(byte(id >> 16))
	if chipSize == 8<<20 && quadIs2TMode() {
		chipSize = 4 << 20
	}
	if chipSize == 0 {
		return "unknown size in the PSRAM ID"
	}
	if err := checkPSRAMSize(chipSize); err != "" {
		return err
	}

	quadCommand(false, quadCmdResetEn, 0, 0)
	quadCommand(false, quadCmdReset, 0, 0)
	quadCommand(false, quadCmdEnterQPI, 0, 0)

	// Disable DCache before touching the SPI0 cache-facing registers and
	// the MMU table below (see the Cache_Disable_DCache doc comment).
	romCacheDisableDCache()
	setQuadCachePhases()

	// Map PSRAM physical page 0 at _psram_start, 64KB pages, fixed=0
	// (physical pages grow linearly with virtual pages).
	psramStart := uintptr(unsafe.Pointer(&_psram_start))
	mmuPages := uint32(psramDeclaredSize() / 65536)
	mmuErr := romCacheDbusMMUSet(mmuAccessSpiram, uint32(psramStart), 0, 64, mmuPages, 0)

	// Re-enable DCache before checking mmuErr so any error string in .rodata
	// is readable. Cache_Disable_DCache above already invalidated all tag memory.
	romCacheEnableDCache(0)
	if mmuErr != 0 {
		return "Cache_Dbus_MMU_Set error"
	}
	return ""
}

// quadChipSize returns the size in bytes from bits 47:40 of the PSRAM ID, or 0
// if the size is unknown. Bits 47:45 are 0, 1 and 2 for 2MB, 4MB and 8MB.
func quadChipSize(eid byte) uintptr {
	if eid == quadEID64MbitTry {
		return 8 << 20
	}
	switch eid >> 5 {
	case 0:
		return 2 << 20
	case 1:
		return 4 << 20
	case 2:
		return 8 << 20
	}
	return 0
}

// quadIs2TMode reports whether the chip is an APS3204 in 2T mode
// (s_check_aps3204_2tmode).
func quadIs2TMode() bool {
	eid := quadCommand(false, quadCmdReadID, quadAddrBits, quadEIDBits)
	b := uint32(eid >> 16)
	eid4716 := b<<24 | b>>24 | (b<<8)&0xff0000 | (b>>8)&0xff00 // __builtin_bswap32
	return (eid4716>>5)&0xfffff == quadEIDAPS32042T
}

// setQuadCachePhases sets the SPI0 commands that the cache sends to the PSRAM
// (config_psram_spi_phases).
func setQuadCachePhases() {
	spi := esp.SPI0
	spi.SetCACHE_SCTRL_USR_SRAM_DIO(0)
	spi.SetCACHE_SCTRL_USR_SRAM_QIO(1)
	spi.SetCACHE_SCTRL_CACHE_SRAM_USR_RCMD(1)
	spi.SetCACHE_SCTRL_CACHE_SRAM_USR_WCMD(1)
	spi.SetSRAM_DWR_CMD_CACHE_SRAM_USR_WR_CMD_BITLEN(quadCmdBits - 1)
	spi.SetSRAM_DWR_CMD_CACHE_SRAM_USR_WR_CMD_VALUE(quadCmdWriteQuad)
	spi.SetSRAM_DRD_CMD_CACHE_SRAM_USR_RD_CMD_BITLEN(quadCmdBits - 1)
	spi.SetSRAM_DRD_CMD_CACHE_SRAM_USR_RD_CMD_VALUE(quadCmdReadQuad)
	spi.SetCACHE_SCTRL_SRAM_ADDR_BITLEN(quadAddrBits - 1)
	spi.SetCACHE_SCTRL_USR_RD_SRAM_DUMMY(1)
	spi.SetCACHE_SCTRL_SRAM_RDUMMY_CYCLELEN(quadReadQuadDummy - 1)

	// SPI_MEM_CS1_DIS on SPI0.MISC defaults to 1, so without this the cache
	// never selects the PSRAM. The generated SPI0_Type has no named
	// accessor for it.
	spi.MISC.ClearBits(mspiCS1Sel)
}

// quadCommand sends one command to the PSRAM with SPI1 and returns up to 64
// bits that came back. In QPI mode the command goes out on 4 lines. It saves
// and restores the SPI1 registers that the ROM flash functions rely on, as
// psram_exec_cmd does.
func quadCommand(qpi bool, cmd uint32, addrBits uint32, rxBits uint32) uint64 {
	spi := esp.SPI1
	user, user1, user2, ctrl := spi.USER.Get(), spi.USER1.Get(), spi.USER2.Get(), spi.CTRL.Get()
	if qpi {
		romSPISetOpMode(mspiSPI1, romSPIModeQIO)
		spi.SetCTRL_FCMD_QUAD(1)
	} else {
		romSPISetOpMode(mspiSPI1, romSPIModeSlowRd)
	}

	quadAddr = 0
	quadRx = 0
	quadCmd = romSPICmd{
		cmd:          uint16(cmd),
		cmdBitLen:    quadCmdBits,
		addr:         &quadAddr,
		addrBitLen:   addrBits,
		rxData:       (*uint32)(unsafe.Pointer(&quadRx)),
		rxDataBitLen: rxBits,
	}
	romSPICmdConfig(mspiSPI1, &quadCmd)
	romSPICmdStart(mspiSPI1, (*byte)(unsafe.Pointer(&quadRx)), uint16(rxBits/8), mspiCS1Sel, false)

	spi.USER.Set(user)
	spi.USER1.Set(user1)
	spi.USER2.Set(user2)
	spi.CTRL.Set(ctrl)
	return quadRx
}
