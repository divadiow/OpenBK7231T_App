// BDK 3.0.78 forces cfg.u.line to zero during DMA master init. Intercept
// only this translation unit's line selection, before GPIO muxing occurs.
#define spi_ctrl OBK_DMA_SPI_Ctrl
#include <spi_master_dma_bk7231n.c>
#undef spi_ctrl

extern UINT32 spi_ctrl(UINT32 cmd, void *param);

// The SDK copies the reserved bits into the master's configuration. Use a
// per-init tag rather than global state shared with other tasks or SPI users.
#define OBK_LED_MODE_TAG 0x4C45u

int OBK_LED_DMA_Init(UINT32 rate)
{
	SPI_CFG_ST mode;
	mode.u.value = 0;
	mode.u.reserved = OBK_LED_MODE_TAG;
	return bk_spi_master_dma_init(rate, mode.u.value);
}

UINT32 OBK_DMA_SPI_Ctrl(UINT32 cmd, void *param)
{
	if (cmd == CMD_SPI_SET_LINE_MODE && spi_mdev &&
			spi_mdev->cfg.u.reserved == OBK_LED_MODE_TAG) {
		UINT32 line = SPI_USE_3_LINE;
		spi_mdev->cfg.u.reserved = 0;
		spi_mdev->cfg.u.line = line;
		return spi_ctrl(cmd, &line);
	}
	return spi_ctrl(cmd, param);
}
