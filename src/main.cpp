#include <errno.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include "ieee802154_dw1000_regs.h"

#if !defined(TAG_MODE) || !defined(ANCHOR_MODE)
#error "TAG_MODE and ANCHOR_MODE must be defined at compile time"
#endif

#if (TAG_MODE + ANCHOR_MODE) != 1
#error "Exactly one of TAG_MODE or ANCHOR_MODE must be enabled"
#endif

#define LED0_NODE DT_ALIAS(led0)
#define DW1000_NODE DT_NODELABEL(dw1000)

static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(LED0_NODE, gpios);
static const struct gpio_dt_spec dw1000_irq = GPIO_DT_SPEC_GET(DW1000_NODE, int_gpios);
static const struct gpio_dt_spec dw1000_reset = GPIO_DT_SPEC_GET(DW1000_NODE, reset_gpios);

static const struct spi_dt_spec dw1000_spi =
	SPI_DT_SPEC_GET(DW1000_NODE, SPI_WORD_SET(8), 0);

namespace {

constexpr uint8_t DWT_SPI_TRANS_REG_MAX_RANGE = 0x3fU;
constexpr uint8_t DWT_SPI_TRANS_SHORT_MAX_OFFSET = 0x7fU;
constexpr uint8_t DWT_SPI_TRANS_WRITE_OP = BIT(7);
constexpr uint8_t DWT_SPI_TRANS_SUB_ADDR = BIT(6);
constexpr uint8_t DWT_SPI_TRANS_EXTEND_ADDR = BIT(7);
constexpr size_t DWT_SPI_TRANS_MAX_HDR_LEN = 3U;
constexpr uint8_t DWT_FCS_LENGTH = 2U;

constexpr uint32_t DW1000_SPI_WAKEUP_FREQ = 500000U;
constexpr uint32_t DW1000_SPI_INIT_FREQ = 2000000U;
constexpr uint8_t DW1000_CHANNEL = 5U;
constexpr uint8_t DW1000_PRF = DWT_PRF_64M;
constexpr uint8_t DW1000_DATA_RATE = DWT_BR_6M8;
constexpr uint8_t DW1000_RX_PAC = DWT_PAC8;
constexpr uint8_t DW1000_PREAMBLE_CODE = 10U;
constexpr uint8_t DW1000_PREAMBLE_LEN = DWT_PLEN_128;
constexpr uint16_t DW1000_SFD_TIMEOUT = 129U;
constexpr uint16_t DW1000_RX_ANT_DLY = 16450U;
constexpr uint16_t DW1000_TX_ANT_DLY = 16450U;
constexpr uint16_t DW1000_PAN_ID = 0xCAFEU;
constexpr uint16_t DW1000_TAG_ADDR = 0x1234U;
constexpr uint16_t DW1000_ANCHOR_ADDR = 0x4321U;

constexpr uint8_t POLL_MSG = 0x01U;
constexpr uint8_t RESP_MSG = 0x02U;
constexpr uint8_t FINAL_MSG = 0x03U;

constexpr uint64_t DW1000_TIMESTAMP_MASK = 0xFFFFFFFFFFULL;
constexpr double DW1000_TIME_UNITS = 1.0 / (499.2e6 * 128.0);
constexpr double SPEED_OF_LIGHT_M_S = 299702547.0;
constexpr double MAX_NEGATIVE_TOF_DTU_CLAMP = 512.0;
constexpr uint32_t UUS_TO_DWT_TIME = 65536U;
constexpr uint32_t POLL_PERIOD_MS = 1000U;
constexpr uint32_t RESP_TX_DELAY_UUS = 8000U;
constexpr uint32_t FINAL_TX_DELAY_UUS = 8000U;
constexpr uint32_t RESP_RX_TIMEOUT_UUS = 12000U;
constexpr uint32_t FINAL_RX_TIMEOUT_UUS = 12000U;
constexpr uint32_t TX_WAIT_TIMEOUT_MS = 100U;
constexpr uint32_t RX_WAIT_TIMEOUT_MS = 200U;

constexpr uint8_t FRAME_CTRL_0 = 0x41U;
constexpr uint8_t FRAME_CTRL_1 = 0x88U;

constexpr size_t IEEE_HDR_LEN = 9U;
constexpr size_t FRAME_TYPE_INDEX = IEEE_HDR_LEN;
constexpr size_t RESP_TS_PAYLOAD_LEN = 10U;
constexpr size_t FINAL_TS_PAYLOAD_LEN = 15U;
constexpr size_t POLL_FRAME_LEN = IEEE_HDR_LEN + 1U;
constexpr size_t RESP_FRAME_LEN = IEEE_HDR_LEN + 1U + RESP_TS_PAYLOAD_LEN;
constexpr size_t FINAL_FRAME_LEN = IEEE_HDR_LEN + 1U + FINAL_TS_PAYLOAD_LEN;
constexpr size_t RX_BUFFER_SIZE = 64U;

struct dw1000_context {
	struct spi_config slow_spi_cfg;
	const struct spi_config *active_spi_cfg;
	uint8_t next_seq;
};

static dw1000_context g_ctx;

static int gpio_setup(void)
{
	int ret;

	if (!gpio_is_ready_dt(&led)) {
		printk("LED GPIO device is not ready\n");
		return -ENODEV;
	}

	if (!gpio_is_ready_dt(&dw1000_irq) || !gpio_is_ready_dt(&dw1000_reset)) {
		printk("DW1000 GPIO device is not ready\n");
		return -ENODEV;
	}

	ret = gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);
	if (ret < 0) {
		printk("Failed to configure LED: %d\n", ret);
		return ret;
	}

	ret = gpio_pin_configure_dt(&dw1000_irq, GPIO_INPUT);
	if (ret < 0) {
		printk("Failed to configure DW1000 IRQ: %d\n", ret);
		return ret;
	}

	ret = gpio_pin_configure_dt(&dw1000_reset, GPIO_INPUT);
	if (ret < 0) {
		printk("Failed to configure DW1000 reset: %d\n", ret);
		return ret;
	}

	return 0;
}

static void dw1000_set_spi_slow(uint32_t frequency)
{
	g_ctx.slow_spi_cfg.frequency = frequency;
	g_ctx.active_spi_cfg = &g_ctx.slow_spi_cfg;
}

static void dw1000_set_spi_fast(void)
{
	g_ctx.active_spi_cfg = &dw1000_spi.config;
}

static int dw1000_spi_read(uint16_t hdr_len, const uint8_t *hdr_buf, uint32_t data_len, uint8_t *data)
{
	const struct spi_buf tx_buf = {
		const_cast<uint8_t *>(hdr_buf),
		hdr_len,
	};
	const struct spi_buf_set tx = {
		&tx_buf,
		1U,
	};
	struct spi_buf rx_bufs[2] = {
		{nullptr, hdr_len},
		{data, data_len},
	};
	const struct spi_buf_set rx = {
		rx_bufs,
		ARRAY_SIZE(rx_bufs),
	};

	return spi_transceive(dw1000_spi.bus, g_ctx.active_spi_cfg, &tx, &rx);
}

static int dw1000_spi_write(uint16_t hdr_len, const uint8_t *hdr_buf, uint32_t data_len, const uint8_t *data)
{
	struct spi_buf bufs[2] = {
		{const_cast<uint8_t *>(hdr_buf), hdr_len},
		{const_cast<uint8_t *>(data), data_len},
	};
	const struct spi_buf_set tx = {
		bufs,
		ARRAY_SIZE(bufs),
	};

	return spi_write(dw1000_spi.bus, g_ctx.active_spi_cfg, &tx);
}

static int dw1000_spi_transfer(uint8_t reg, uint16_t offset, size_t buf_len, uint8_t *buf, bool write)
{
	uint8_t hdr[DWT_SPI_TRANS_MAX_HDR_LEN] = {0};
	size_t hdr_len = 0U;

	hdr[0] = reg & DWT_SPI_TRANS_REG_MAX_RANGE;
	hdr_len++;

	if (offset != 0U) {
		hdr[0] |= DWT_SPI_TRANS_SUB_ADDR;
		hdr[1] = offset & DWT_SPI_TRANS_SHORT_MAX_OFFSET;
		hdr_len++;

		if (offset > DWT_SPI_TRANS_SHORT_MAX_OFFSET) {
			hdr[1] |= DWT_SPI_TRANS_EXTEND_ADDR;
			hdr[2] = static_cast<uint8_t>(offset >> 7);
			hdr_len++;
		}
	}

	if (write) {
		hdr[0] |= DWT_SPI_TRANS_WRITE_OP;
		return dw1000_spi_write(hdr_len, hdr, buf_len, buf);
	}

	return dw1000_spi_read(hdr_len, hdr, buf_len, buf);
}

static int dw1000_register_read(uint8_t reg, uint16_t offset, size_t len, uint8_t *buf)
{
	return dw1000_spi_transfer(reg, offset, len, buf, false);
}

static int dw1000_register_write(uint8_t reg, uint16_t offset, size_t len, const uint8_t *buf)
{
	return dw1000_spi_transfer(reg, offset, len, const_cast<uint8_t *>(buf), true);
}

static uint8_t dw1000_reg_read_u8(uint8_t reg, uint16_t offset)
{
	uint8_t value = 0U;
	dw1000_register_read(reg, offset, sizeof(value), &value);
	return value;
}

static uint32_t dw1000_reg_read_u32(uint8_t reg, uint16_t offset)
{
	uint8_t buf[sizeof(uint32_t)] = {0};
	dw1000_register_read(reg, offset, sizeof(buf), buf);
	return sys_get_le32(buf);
}

static uint64_t dw1000_reg_read_u40(uint8_t reg, uint16_t offset)
{
	uint8_t buf[5] = {0};
	uint64_t value = 0U;

	dw1000_register_read(reg, offset, sizeof(buf), buf);
	for (size_t i = 0; i < sizeof(buf); ++i) {
		value |= static_cast<uint64_t>(buf[i]) << (8U * i);
	}

	return value & DW1000_TIMESTAMP_MASK;
}

static void dw1000_reg_write_u8(uint8_t reg, uint16_t offset, uint8_t value)
{
	dw1000_register_write(reg, offset, sizeof(value), &value);
}

static void dw1000_reg_write_u16(uint8_t reg, uint16_t offset, uint16_t value)
{
	uint8_t buf[sizeof(uint16_t)];
	sys_put_le16(value, buf);
	dw1000_register_write(reg, offset, sizeof(buf), buf);
}

static void dw1000_reg_write_u32(uint8_t reg, uint16_t offset, uint32_t value)
{
	uint8_t buf[sizeof(uint32_t)];
	sys_put_le32(value, buf);
	dw1000_register_write(reg, offset, sizeof(buf), buf);
}

static void dw1000_reg_write_u40(uint8_t reg, uint16_t offset, uint64_t value)
{
	uint8_t buf[5];

	value &= DW1000_TIMESTAMP_MASK;
	for (size_t i = 0; i < sizeof(buf); ++i) {
		buf[i] = static_cast<uint8_t>((value >> (8U * i)) & 0xffU);
	}

	dw1000_register_write(reg, offset, sizeof(buf), buf);
}

static void dw1000_write_sys_status(uint64_t mask)
{
	dw1000_reg_write_u40(DWT_SYS_STATUS_ID, DWT_SYS_STATUS_OFFSET, mask);
}

static uint64_t dw1000_read_sys_status(void)
{
	return dw1000_reg_read_u40(DWT_SYS_STATUS_ID, DWT_SYS_STATUS_OFFSET);
}

static void dw1000_set_sysclks_xti(bool ldeload)
{
	uint16_t clks = BIT(9) | DWT_PMSC_CTRL0_SYSCLKS_19M;

	if (ldeload) {
		clks |= BIT(8);
	}

	dw1000_reg_write_u16(DWT_PMSC_ID, DWT_PMSC_CTRL0_OFFSET, clks);
}

static void dw1000_set_sysclks_auto(void)
{
	uint8_t sclks = DWT_PMSC_CTRL0_SYSCLKS_AUTO |
			DWT_PMSC_CTRL0_RXCLKS_AUTO |
			DWT_PMSC_CTRL0_TXCLKS_AUTO;

	dw1000_reg_write_u8(DWT_PMSC_ID, DWT_PMSC_CTRL0_OFFSET, sclks);
}

static uint32_t dw1000_otpmem_read(uint16_t otp_addr)
{
	dw1000_reg_write_u16(DWT_OTP_IF_ID, DWT_OTP_ADDR, otp_addr);
	dw1000_reg_write_u8(DWT_OTP_IF_ID, DWT_OTP_CTRL, DWT_OTP_CTRL_OTPREAD | DWT_OTP_CTRL_OTPRDEN);
	dw1000_reg_write_u8(DWT_OTP_IF_ID, DWT_OTP_CTRL, 0x00);
	return dw1000_reg_read_u32(DWT_OTP_IF_ID, DWT_OTP_RDAT);
}

static int dw1000_hw_reset(void)
{
	int ret = gpio_pin_configure_dt(&dw1000_reset, GPIO_OUTPUT_ACTIVE);

	if (ret < 0) {
		return ret;
	}

	k_sleep(K_MSEC(1));
	ret = gpio_pin_set_dt(&dw1000_reset, 0);
	if (ret < 0) {
		return ret;
	}

	k_sleep(K_MSEC(5));
	return gpio_pin_configure_dt(&dw1000_reset, GPIO_INPUT);
}

static void dw1000_disable_txrx(void)
{
	dw1000_reg_write_u8(DWT_SYS_CTRL_ID, DWT_SYS_CTRL_OFFSET, DWT_SYS_CTRL_TRXOFF);
	dw1000_write_sys_status(DWT_SYS_STATUS_ALL_RX_GOOD |
				 DWT_SYS_STATUS_ALL_RX_TO |
				 DWT_SYS_STATUS_ALL_RX_ERR |
				 DWT_SYS_STATUS_ALL_TX |
				 DWT_SYS_STATUS_HPDWARN |
				 DWT_SYS_STATUS_TXPUTE);
}

static void dw1000_reset_rfrx(void)
{
	dw1000_reg_write_u8(DWT_PMSC_ID, DWT_PMSC_CTRL0_SOFTRESET_OFFSET, DWT_PMSC_CTRL0_RESET_RX);
	dw1000_reg_write_u8(DWT_PMSC_ID, DWT_PMSC_CTRL0_SOFTRESET_OFFSET, DWT_PMSC_CTRL0_RESET_CLEAR);
}

static int dw1000_enable_rx(uint16_t timeout_uus)
{
	uint32_t sys_cfg = dw1000_reg_read_u32(DWT_SYS_CFG_ID, 0);

	if (timeout_uus != 0U) {
		dw1000_reg_write_u16(DWT_RX_FWTO_ID, DWT_RX_FWTO_OFFSET, timeout_uus);
		sys_cfg |= DWT_SYS_CFG_RXWTOE;
	} else {
		sys_cfg &= ~DWT_SYS_CFG_RXWTOE;
	}

	dw1000_reg_write_u32(DWT_SYS_CFG_ID, 0, sys_cfg);
	dw1000_reg_write_u16(DWT_SYS_CTRL_ID, DWT_SYS_CTRL_OFFSET, DWT_SYS_CTRL_RXENAB);

	return 0;
}

static int dw1000_initialise_dev(void)
{
	uint32_t otp_val = 0U;
	uint8_t xtal_trim;

	dw1000_set_sysclks_xti(false);

	dw1000_reg_write_u16(DWT_PMSC_ID, DWT_PMSC_CTRL1_OFFSET, DWT_PMSC_CTRL1_PKTSEQ_DISABLE);
	dw1000_reg_write_u32(DWT_SYS_STATUS_ID, 0, DWT_SYS_STATUS_MASK_32);

	dw1000_reg_write_u8(DWT_PMSC_ID, DWT_PMSC_CTRL0_SOFTRESET_OFFSET, DWT_PMSC_CTRL0_RESET_ALL);
	k_sleep(K_MSEC(1));
	dw1000_reg_write_u8(DWT_PMSC_ID, DWT_PMSC_CTRL0_SOFTRESET_OFFSET, DWT_PMSC_CTRL0_RESET_CLEAR);

	dw1000_set_sysclks_xti(false);
	dw1000_reg_write_u8(DWT_EXT_SYNC_ID, DWT_EC_CTRL_OFFSET, DWT_EC_CTRL_PLLLCK);

	otp_val = dw1000_otpmem_read(DWT_OTP_LDOTUNE_ADDR);
	if ((otp_val & 0xffU) != 0U) {
		dw1000_reg_write_u8(DWT_OTP_IF_ID, DWT_OTP_SF, DWT_OTP_SF_LDO_KICK);
	}

	otp_val = dw1000_otpmem_read(DWT_OTP_XTRIM_ADDR);
	xtal_trim = otp_val & DWT_FS_XTALT_MASK;
	if (xtal_trim == 0U) {
		xtal_trim = DWT_FS_XTALT_MIDRANGE;
	}

	xtal_trim |= BIT(6) | BIT(5);
	dw1000_reg_write_u8(DWT_FS_CTRL_ID, DWT_FS_XTALT_OFFSET, xtal_trim);

	dw1000_set_sysclks_xti(true);
	dw1000_reg_write_u16(DWT_OTP_IF_ID, DWT_OTP_CTRL, DWT_OTP_CTRL_LDELOAD);
	k_sleep(K_MSEC(1));
	dw1000_set_sysclks_xti(false);
	dw1000_set_sysclks_auto();

	if ((dw1000_reg_read_u8(DWT_SYS_STATUS_ID, 0) & DWT_SYS_STATUS_CPLOCK) == 0U) {
		printk("DW1000 PLL did not lock\n");
		return -EIO;
	}

	dw1000_set_spi_fast();
	dw1000_reg_write_u16(DWT_LDE_IF_ID, DWT_LDE_RXANTD_OFFSET, DW1000_RX_ANT_DLY);
	dw1000_reg_write_u16(DWT_TX_ANTD_ID, DWT_TX_ANTD_OFFSET, DW1000_TX_ANT_DLY);

	dw1000_reg_write_u8(DWT_AON_ID, DWT_AON_CFG1_OFFSET, 0);
	dw1000_reg_write_u16(DWT_AON_ID, DWT_AON_WCFG_OFFSET,
			     DWT_AON_WCFG_ONW_LDC | DWT_AON_WCFG_ONW_LLDE | DWT_AON_WCFG_PRES_SLEEP);
	dw1000_reg_write_u8(DWT_AON_ID, DWT_AON_CFG0_OFFSET, DWT_AON_CFG0_WAKE_SPI | DWT_AON_CFG0_SLEEP_EN);

	return 0;
}

static int dw1000_configure_phy(void)
{
	uint8_t chan_idx = dwt_ch_to_cfg[DW1000_CHANNEL];
	uint16_t lde_repc = dwt_lde_repc_defs[DW1000_PREAMBLE_CODE];
	uint16_t agc_tune1 = dwt_agc_tune1_defs[DW1000_PRF];
	uint8_t rxctrlh = dwt_rxctrlh_defs[chan_idx];
	uint32_t txctrl = dwt_txctrl_defs[chan_idx];
	uint8_t pll_tune = dwt_plltune_defs[chan_idx];
	uint32_t pll_cfg = dwt_pllcfg_defs[chan_idx];
	uint32_t tune2 = dwt_tune2_defs[DW1000_PRF][DW1000_RX_PAC];
	uint16_t tune1a = dwt_tune1a_defs[DW1000_PRF];
	uint16_t tune0b = dwt_tune0b_defs[DW1000_DATA_RATE][0];
	uint8_t pgdelay = dwt_pgdelay_defs[chan_idx];
	uint16_t tune1b = DWT_DRX_TUNE1b_850K_6M8;
	uint8_t tune4h = DWT_DRX_TUNE4H_PRE128PLUS;
	uint32_t power = dwt_txpwr_stxp0_64[chan_idx];
	uint32_t sys_cfg = dw1000_reg_read_u32(DWT_SYS_CFG_ID, 0);
	uint32_t chan_ctrl = 0U;
	uint32_t tx_fctrl;

	sys_cfg &= ~DWT_SYS_CFG_PHR_MODE_11;
	sys_cfg &= ~DWT_SYS_CFG_RXM110K;
	dw1000_reg_write_u32(DWT_SYS_CFG_ID, 0, sys_cfg);

	dw1000_reg_write_u16(DWT_LDE_IF_ID, DWT_LDE_REPC_OFFSET, lde_repc);
	dw1000_reg_write_u8(DWT_LDE_IF_ID, DWT_LDE_CFG1_OFFSET, DWT_DEFAULT_LDE_CFG1);
	dw1000_reg_write_u16(DWT_LDE_IF_ID, DWT_LDE_CFG2_OFFSET, DWT_DEFAULT_LDE_CFG2_PRF64);

	dw1000_reg_write_u32(DWT_FS_CTRL_ID, DWT_FS_PLLCFG_OFFSET, pll_cfg);
	dw1000_reg_write_u8(DWT_FS_CTRL_ID, DWT_FS_PLLTUNE_OFFSET, pll_tune);
	dw1000_reg_write_u8(DWT_RF_CONF_ID, DWT_RF_RXCTRLH_OFFSET, rxctrlh);
	dw1000_reg_write_u32(DWT_RF_CONF_ID, DWT_RF_TXCTRL_OFFSET, txctrl);

	dw1000_reg_write_u16(DWT_DRX_CONF_ID, DWT_DRX_TUNE0b_OFFSET, tune0b);
	dw1000_reg_write_u16(DWT_DRX_CONF_ID, DWT_DRX_TUNE1a_OFFSET, tune1a);
	dw1000_reg_write_u16(DWT_DRX_CONF_ID, DWT_DRX_TUNE1b_OFFSET, tune1b);
	dw1000_reg_write_u32(DWT_DRX_CONF_ID, DWT_DRX_TUNE2_OFFSET, tune2);
	dw1000_reg_write_u8(DWT_DRX_CONF_ID, DWT_DRX_TUNE4H_OFFSET, tune4h);
	dw1000_reg_write_u16(DWT_DRX_CONF_ID, DWT_DRX_SFDTOC_OFFSET, DW1000_SFD_TIMEOUT);

	dw1000_reg_write_u16(DWT_AGC_CTRL_ID, DWT_AGC_TUNE1_OFFSET, agc_tune1);
	dw1000_reg_write_u32(DWT_AGC_CTRL_ID, DWT_AGC_TUNE2_OFFSET, DWT_AGC_TUNE2_VAL);

	chan_ctrl |= (DW1000_CHANNEL & DWT_CHAN_CTRL_TX_CHAN_MASK);
	chan_ctrl |= ((DW1000_CHANNEL << DWT_CHAN_CTRL_RX_CHAN_SHIFT) & DWT_CHAN_CTRL_RX_CHAN_MASK);
	chan_ctrl |= (BIT(DW1000_PRF) << DWT_CHAN_CTRL_RXFPRF_SHIFT) & DWT_CHAN_CTRL_RXFPRF_MASK;
	chan_ctrl |= (DW1000_PREAMBLE_CODE << DWT_CHAN_CTRL_TX_PCOD_SHIFT) & DWT_CHAN_CTRL_TX_PCOD_MASK;
	chan_ctrl |= (DW1000_PREAMBLE_CODE << DWT_CHAN_CTRL_RX_PCOD_SHIFT) & DWT_CHAN_CTRL_RX_PCOD_MASK;
	dw1000_reg_write_u32(DWT_CHAN_CTRL_ID, 0, chan_ctrl);

	tx_fctrl = dwt_plen_cfg[DW1000_PREAMBLE_LEN] |
		   (BIT(DW1000_PRF) << DWT_TX_FCTRL_TXPRF_SHFT) |
		   (DW1000_DATA_RATE << DWT_TX_FCTRL_TXBR_SHFT);
	dw1000_reg_write_u32(DWT_TX_FCTRL_ID, 0, tx_fctrl);

	dw1000_reg_write_u8(DWT_TX_CAL_ID, DWT_TC_PGDELAY_OFFSET, pgdelay);
	dw1000_reg_write_u32(DWT_TX_POWER_ID, 0, power);
	dw1000_reg_write_u8(DWT_SYS_CTRL_ID, DWT_SYS_CTRL_OFFSET, DWT_SYS_CTRL_TXSTRT | DWT_SYS_CTRL_TRXOFF);

	return 0;
}

static void dw1000_configure_addresses(uint16_t short_addr)
{
	dw1000_reg_write_u16(DWT_PANADR_ID, DWT_PANADR_SHORT_ADDR_OFFSET, short_addr);
	dw1000_reg_write_u16(DWT_PANADR_ID, DWT_PANADR_PAN_ID_OFFSET, DW1000_PAN_ID);
}

static int dw1000_init(void)
{
	uint32_t dev_id;
	int ret;

	if (!spi_is_ready_dt(&dw1000_spi)) {
		printk("DW1000 SPI bus is not ready\n");
		return -ENODEV;
	}

	ret = gpio_setup();
	if (ret < 0) {
		return ret;
	}

	g_ctx.slow_spi_cfg = dw1000_spi.config;
	g_ctx.next_seq = 0U;
	dw1000_set_spi_slow(DW1000_SPI_INIT_FREQ);

	ret = dw1000_hw_reset();
	if (ret < 0) {
		printk("DW1000 reset failed: %d\n", ret);
		return ret;
	}

	dw1000_set_spi_slow(DW1000_SPI_WAKEUP_FREQ);
	dev_id = dw1000_reg_read_u32(DWT_DEV_ID_ID, 0);
	if (dev_id != DWT_DEVICE_ID) {
		uint8_t wakeup_buf[32] = {0};

		dw1000_register_read(0, 0, sizeof(wakeup_buf), wakeup_buf);
		k_sleep(K_MSEC(5));
		dev_id = dw1000_reg_read_u32(DWT_DEV_ID_ID, 0);
	}

	if (dev_id != DWT_DEVICE_ID) {
		printk("Unexpected DW1000 DEV_ID: 0x%08x\n", dev_id);
		return -ENODEV;
	}

	dw1000_set_spi_slow(DW1000_SPI_INIT_FREQ);

	ret = dw1000_initialise_dev();
	if (ret < 0) {
		return ret;
	}

	ret = dw1000_configure_phy();
	if (ret < 0) {
		return ret;
	}

#if TAG_MODE
	dw1000_configure_addresses(DW1000_TAG_ADDR);
	printk("DW1000 initialized in TAG mode\n");
#else
	dw1000_configure_addresses(DW1000_ANCHOR_ADDR);
	printk("DW1000 initialized in ANCHOR mode\n");
#endif

	dw1000_disable_txrx();
	dw1000_write_sys_status(DWT_SYS_STATUS_MASK_32);

	return 0;
}

static uint64_t get_tx_timestamp(void)
{
	return dw1000_reg_read_u40(DWT_TX_TIME_ID, DWT_TX_TIME_TX_STAMP_OFFSET);
}

static uint64_t get_rx_timestamp(void)
{
	return dw1000_reg_read_u40(DWT_RX_TIME_ID, DWT_RX_TIME_RX_STAMP_OFFSET);
}

static uint64_t dw1000_timestamp_diff(uint64_t later, uint64_t earlier)
{
	return (later - earlier) & DW1000_TIMESTAMP_MASK;
}

static uint16_t dw1000_us_to_rx_timeout_uus(uint32_t timeout_uus)
{
	return static_cast<uint16_t>(timeout_uus);
}

static uint8_t *frame_header(uint8_t *frame, uint16_t src, uint16_t dst, uint8_t seq)
{
	frame[0] = FRAME_CTRL_0;
	frame[1] = FRAME_CTRL_1;
	frame[2] = seq;
	sys_put_le16(DW1000_PAN_ID, &frame[3]);
	sys_put_le16(dst, &frame[5]);
	sys_put_le16(src, &frame[7]);
	return &frame[FRAME_TYPE_INDEX];
}

static void write_ts40(uint8_t *dst, uint64_t ts)
{
	ts &= DW1000_TIMESTAMP_MASK;
	for (size_t i = 0; i < 5U; ++i) {
		dst[i] = static_cast<uint8_t>((ts >> (8U * i)) & 0xffU);
	}
}

static uint64_t read_ts40(const uint8_t *src)
{
	uint64_t ts = 0U;

	for (size_t i = 0; i < 5U; ++i) {
		ts |= static_cast<uint64_t>(src[i]) << (8U * i);
	}

	return ts & DW1000_TIMESTAMP_MASK;
}

static int dw1000_prepare_tx(const uint8_t *frame, size_t len)
{
	uint32_t tx_fctrl;
	int ret = dw1000_register_write(DWT_TX_BUFFER_ID, 0, len, frame);

	if (ret < 0) {
		return ret;
	}

	tx_fctrl = dw1000_reg_read_u32(DWT_TX_FCTRL_ID, 0);
	tx_fctrl &= ~(DWT_TX_FCTRL_TFLEN_MASK | DWT_TX_FCTRL_TFLE_MASK | DWT_TX_FCTRL_TXBOFFS_MASK);
	tx_fctrl |= (len + DWT_FCS_LENGTH) & DWT_TX_FCTRL_TFLEN_MASK;
	tx_fctrl |= DWT_TX_FCTRL_TR;
	dw1000_reg_write_u32(DWT_TX_FCTRL_ID, 0, tx_fctrl);

	return 0;
}

static int dw1000_wait_for_tx_complete(uint32_t timeout_ms)
{
	int64_t deadline = k_uptime_get() + timeout_ms;

	while (k_uptime_get() < deadline) {
		uint64_t status = dw1000_read_sys_status();

		if (status & DWT_SYS_STATUS_TXFRS) {
			dw1000_write_sys_status(DWT_SYS_STATUS_ALL_TX);
			return 0;
		}

		if (status & (DWT_SYS_STATUS_HPDWARN | DWT_SYS_STATUS_TXBERR | DWT_SYS_STATUS_TXPUTE)) {
			dw1000_write_sys_status(status & (DWT_SYS_STATUS_HPDWARN | DWT_SYS_STATUS_TXBERR | DWT_SYS_STATUS_TXPUTE));
			return -EIO;
		}

		k_sleep(K_MSEC(1));
	}

	return -ETIMEDOUT;
}

static int dw1000_wait_for_rx_frame(uint8_t *frame, size_t *frame_len, uint32_t timeout_ms)
{
	int64_t deadline = k_uptime_get() + timeout_ms;

	while (k_uptime_get() < deadline) {
		uint64_t status = dw1000_read_sys_status();

		if (status & DWT_SYS_STATUS_RXFCG) {
			uint32_t rx_finfo = dw1000_reg_read_u32(DWT_RX_FINFO_ID, DWT_RX_FINFO_OFFSET);
			uint16_t len = rx_finfo & DWT_RX_FINFO_RXFLEN_MASK;

			if (len >= DWT_FCS_LENGTH) {
				len -= DWT_FCS_LENGTH;
			}

			if (len > RX_BUFFER_SIZE) {
				dw1000_write_sys_status(DWT_SYS_STATUS_ALL_RX_GOOD);
				dw1000_disable_txrx();
				dw1000_reset_rfrx();
				return -EMSGSIZE;
			}

			dw1000_register_read(DWT_RX_BUFFER_ID, 0, len, frame);
			*frame_len = len;
			dw1000_write_sys_status(DWT_SYS_STATUS_ALL_RX_GOOD);
			return 0;
		}

		if (status & (DWT_SYS_STATUS_ALL_RX_ERR | DWT_SYS_STATUS_ALL_RX_TO)) {
			dw1000_write_sys_status(status & (DWT_SYS_STATUS_ALL_RX_ERR | DWT_SYS_STATUS_ALL_RX_TO));
			dw1000_disable_txrx();
			dw1000_reset_rfrx();
			return -ETIMEDOUT;
		}

		k_sleep(K_MSEC(1));
	}

	dw1000_disable_txrx();
	dw1000_reset_rfrx();
	return -ETIMEDOUT;
}

#if TAG_MODE
static int send_poll(uint8_t *seq, uint64_t *poll_tx_ts)
{
	uint8_t frame[POLL_FRAME_LEN] = {0};
	uint8_t current_seq = g_ctx.next_seq++;
	uint8_t *payload = frame_header(frame, DW1000_TAG_ADDR, DW1000_ANCHOR_ADDR, current_seq);
	int ret;

	payload[0] = POLL_MSG;

	dw1000_disable_txrx();
	dw1000_write_sys_status(DWT_SYS_STATUS_ALL_TX | DWT_SYS_STATUS_ALL_RX_GOOD |
				 DWT_SYS_STATUS_ALL_RX_ERR | DWT_SYS_STATUS_ALL_RX_TO);

	ret = dw1000_prepare_tx(frame, sizeof(frame));
	if (ret < 0) {
		return ret;
	}

	dw1000_reg_write_u8(DWT_SYS_CTRL_ID, DWT_SYS_CTRL_OFFSET, DWT_SYS_CTRL_TXSTRT);
	ret = dw1000_wait_for_tx_complete(TX_WAIT_TIMEOUT_MS);
	if (ret < 0) {
		return ret;
	}

	*seq = current_seq;
	*poll_tx_ts = get_tx_timestamp();
	printk("TAG: sent POLL seq=%u tx_ts=%llu\n", current_seq, *poll_tx_ts);

	return 0;
}

static int wait_for_response(uint8_t expected_seq, uint64_t *resp_rx_ts)
{
	uint8_t frame[RX_BUFFER_SIZE] = {0};
	size_t frame_len = 0U;
	uint16_t src;
	uint16_t dst;
	int ret;

	dw1000_disable_txrx();
	dw1000_enable_rx(dw1000_us_to_rx_timeout_uus(RESP_RX_TIMEOUT_UUS));

	ret = dw1000_wait_for_rx_frame(frame, &frame_len, RX_WAIT_TIMEOUT_MS);
	if (ret < 0) {
		printk("TAG: response wait failed: %d\n", ret);
		return ret;
	}

	*resp_rx_ts = get_rx_timestamp();

	if (frame_len < RESP_FRAME_LEN) {
		printk("TAG: short response frame len=%u\n", static_cast<unsigned int>(frame_len));
		return -EMSGSIZE;
	}

	if (frame[0] != FRAME_CTRL_0 || frame[1] != FRAME_CTRL_1) {
		printk("TAG: bad frame control\n");
		return -EBADMSG;
	}

	if (frame[2] != expected_seq) {
		printk("TAG: wrong sequence got=%u expected=%u\n", frame[2], expected_seq);
		return -EBADMSG;
	}

	src = sys_get_le16(&frame[7]);
	dst = sys_get_le16(&frame[5]);
	if (src != DW1000_ANCHOR_ADDR || dst != DW1000_TAG_ADDR) {
		printk("TAG: wrong addresses src=0x%04x dst=0x%04x\n", src, dst);
		return -EBADMSG;
	}

	if (frame[FRAME_TYPE_INDEX] != RESP_MSG) {
		printk("TAG: wrong frame type=0x%02x\n", frame[FRAME_TYPE_INDEX]);
		return -EBADMSG;
	}

	printk("TAG: received RESP seq=%u rx_ts=%llu\n", expected_seq, *resp_rx_ts);

	return 0;
}

static int send_final(uint8_t seq, uint64_t poll_tx_ts, uint64_t resp_rx_ts, uint64_t *final_tx_ts)
{
	uint8_t frame[FINAL_FRAME_LEN] = {0};
	uint8_t *payload = frame_header(frame, DW1000_TAG_ADDR, DW1000_ANCHOR_ADDR, seq);
	uint64_t final_tx_time_raw = resp_rx_ts + (static_cast<uint64_t>(FINAL_TX_DELAY_UUS) * UUS_TO_DWT_TIME);
	uint32_t dx_time = static_cast<uint32_t>((final_tx_time_raw >> 8) & 0xFFFFFFFFUL);
	uint64_t programmed_final_tx_ts = ((static_cast<uint64_t>(dx_time & 0xFFFFFFFEUL)) << 8) + DW1000_TX_ANT_DLY;
	uint64_t now_ts;
	uint64_t delta_dtu;
	int ret;

	payload[0] = FINAL_MSG;
	write_ts40(&payload[1], poll_tx_ts);
	write_ts40(&payload[6], resp_rx_ts);
	write_ts40(&payload[11], programmed_final_tx_ts);

	dw1000_disable_txrx();
	dw1000_write_sys_status(DWT_SYS_STATUS_ALL_TX | DWT_SYS_STATUS_ALL_RX_GOOD |
				 DWT_SYS_STATUS_ALL_RX_ERR | DWT_SYS_STATUS_ALL_RX_TO);

	ret = dw1000_prepare_tx(frame, sizeof(frame));
	if (ret < 0) {
		return ret;
	}

	now_ts = dw1000_reg_read_u40(DWT_SYS_TIME_ID, DWT_SYS_TIME_OFFSET);
	delta_dtu = dw1000_timestamp_diff(final_tx_time_raw, now_ts);
	if (delta_dtu < (2U * UUS_TO_DWT_TIME)) {
		printk("TAG: final slot too close seq=%u now=%llu target=%llu delta_dtu=%llu\n",
		       seq, now_ts, final_tx_time_raw, delta_dtu);
		return -EAGAIN;
	}

	dw1000_reg_write_u32(DWT_DX_TIME_ID, 1, dx_time);
	dw1000_reg_write_u8(DWT_SYS_CTRL_ID, DWT_SYS_CTRL_OFFSET, DWT_SYS_CTRL_TXSTRT | DWT_SYS_CTRL_TXDLYS);

	ret = dw1000_wait_for_tx_complete(TX_WAIT_TIMEOUT_MS);
	if (ret < 0) {
		uint64_t status = dw1000_read_sys_status();

		printk("TAG: delayed FINAL TX failed: %d status=0x%08llx now=%llu target=%llu\n",
		       ret, status, dw1000_reg_read_u40(DWT_SYS_TIME_ID, DWT_SYS_TIME_OFFSET), final_tx_time_raw);
		return ret;
	}

	*final_tx_ts = get_tx_timestamp();
	printk("TAG: sent FINAL seq=%u final_tx_ts=%llu\n", seq, *final_tx_ts);

	return 0;
}
#endif

#if ANCHOR_MODE
static int send_response(uint8_t seq, uint64_t poll_rx_ts)
{
	uint8_t frame[RESP_FRAME_LEN] = {0};
	uint8_t *payload = frame_header(frame, DW1000_ANCHOR_ADDR, DW1000_TAG_ADDR, seq);
	uint64_t resp_tx_time_raw = poll_rx_ts + (static_cast<uint64_t>(RESP_TX_DELAY_UUS) * UUS_TO_DWT_TIME);
	uint32_t dx_time = static_cast<uint32_t>((resp_tx_time_raw >> 8) & 0xFFFFFFFFUL);
	uint64_t resp_tx_ts = ((static_cast<uint64_t>(dx_time & 0xFFFFFFFEUL)) << 8) + DW1000_TX_ANT_DLY;
	uint64_t now_ts;
	uint64_t delta_dtu;
	int ret;

	payload[0] = RESP_MSG;
	write_ts40(&payload[1], poll_rx_ts);
	write_ts40(&payload[6], resp_tx_ts);

	dw1000_disable_txrx();
	dw1000_write_sys_status(DWT_SYS_STATUS_ALL_TX | DWT_SYS_STATUS_ALL_RX_GOOD |
				 DWT_SYS_STATUS_ALL_RX_ERR | DWT_SYS_STATUS_ALL_RX_TO);

	ret = dw1000_prepare_tx(frame, sizeof(frame));
	if (ret < 0) {
		return ret;
	}

	now_ts = dw1000_reg_read_u40(DWT_SYS_TIME_ID, DWT_SYS_TIME_OFFSET);
	delta_dtu = dw1000_timestamp_diff(resp_tx_time_raw, now_ts);
	if (delta_dtu < (2U * UUS_TO_DWT_TIME)) {
		printk("ANCHOR: response slot too close seq=%u now=%llu target=%llu delta_dtu=%llu\n",
		       seq, now_ts, resp_tx_time_raw, delta_dtu);
		return -EAGAIN;
	}

	dw1000_reg_write_u32(DWT_DX_TIME_ID, 1, dx_time);
	dw1000_reg_write_u8(DWT_SYS_CTRL_ID, DWT_SYS_CTRL_OFFSET, DWT_SYS_CTRL_TXSTRT | DWT_SYS_CTRL_TXDLYS);

	ret = dw1000_wait_for_tx_complete(TX_WAIT_TIMEOUT_MS);
	if (ret < 0) {
		uint64_t status = dw1000_read_sys_status();

		printk("ANCHOR: delayed RESP TX failed: %d status=0x%08llx now=%llu target=%llu\n",
		       ret, status, dw1000_reg_read_u40(DWT_SYS_TIME_ID, DWT_SYS_TIME_OFFSET), resp_tx_time_raw);
		return ret;
	}

	return 0;
}

static int wait_for_final(uint8_t expected_seq,
			  uint64_t *final_rx_ts,
			  uint64_t *poll_tx_ts_tag,
			  uint64_t *resp_rx_ts_tag,
			  uint64_t *final_tx_ts_tag)
{
	uint8_t frame[RX_BUFFER_SIZE] = {0};
	size_t frame_len = 0U;
	uint16_t src;
	uint16_t dst;
	int ret;

	dw1000_disable_txrx();
	dw1000_enable_rx(dw1000_us_to_rx_timeout_uus(FINAL_RX_TIMEOUT_UUS));

	ret = dw1000_wait_for_rx_frame(frame, &frame_len, RX_WAIT_TIMEOUT_MS);
	if (ret < 0) {
		printk("ANCHOR: final wait failed: %d\n", ret);
		return ret;
	}

	*final_rx_ts = get_rx_timestamp();

	if (frame_len < FINAL_FRAME_LEN) {
		printk("ANCHOR: short FINAL frame len=%u\n", static_cast<unsigned int>(frame_len));
		return -EMSGSIZE;
	}

	if (frame[0] != FRAME_CTRL_0 || frame[1] != FRAME_CTRL_1) {
		printk("ANCHOR: bad FINAL frame control\n");
		return -EBADMSG;
	}

	if (frame[2] != expected_seq) {
		printk("ANCHOR: wrong FINAL sequence got=%u expected=%u\n", frame[2], expected_seq);
		return -EBADMSG;
	}

	src = sys_get_le16(&frame[7]);
	dst = sys_get_le16(&frame[5]);
	if (src != DW1000_TAG_ADDR || dst != DW1000_ANCHOR_ADDR) {
		printk("ANCHOR: wrong FINAL addresses src=0x%04x dst=0x%04x\n", src, dst);
		return -EBADMSG;
	}

	if (frame[FRAME_TYPE_INDEX] != FINAL_MSG) {
		printk("ANCHOR: wrong FINAL frame type=0x%02x\n", frame[FRAME_TYPE_INDEX]);
		return -EBADMSG;
	}

	*poll_tx_ts_tag = read_ts40(&frame[FRAME_TYPE_INDEX + 1]);
	*resp_rx_ts_tag = read_ts40(&frame[FRAME_TYPE_INDEX + 6]);
	*final_tx_ts_tag = read_ts40(&frame[FRAME_TYPE_INDEX + 11]);

	printk("ANCHOR: received FINAL seq=%u final_rx_ts=%llu poll_tx_ts=%llu resp_rx_ts=%llu final_tx_ts=%llu\n",
	       expected_seq, *final_rx_ts, *poll_tx_ts_tag, *resp_rx_ts_tag, *final_tx_ts_tag);

	return 0;
}
#endif

#if TAG_MODE || ANCHOR_MODE
static double calculate_distance(uint64_t poll_tx_ts_tag,
				 uint64_t resp_rx_ts_tag,
				 uint64_t final_tx_ts_tag,
				 uint64_t poll_rx_ts_anchor,
				 uint64_t resp_tx_ts_anchor,
				 uint64_t final_rx_ts_anchor)
{
	double ra = static_cast<double>(dw1000_timestamp_diff(resp_rx_ts_tag, poll_tx_ts_tag));
	double rb = static_cast<double>(dw1000_timestamp_diff(final_rx_ts_anchor, resp_tx_ts_anchor));
	double da = static_cast<double>(dw1000_timestamp_diff(final_tx_ts_tag, resp_rx_ts_tag));
	double db = static_cast<double>(dw1000_timestamp_diff(resp_tx_ts_anchor, poll_rx_ts_anchor));
	double denom = ra + rb + da + db;

	if (denom <= 0.0) {
		return -1.0;
	}

	double tof_dtu = ((ra * rb) - (da * db)) / denom;

	if (tof_dtu < 0.0 && tof_dtu > -MAX_NEGATIVE_TOF_DTU_CLAMP) {
		int32_t tof_milli = static_cast<int32_t>((-tof_dtu * 1000.0) + 0.5);

		printk("ANCHOR: clamping small negative ToF tof_dtu=-%d.%03d\n",
		       tof_milli / 1000, tof_milli % 1000);
		tof_dtu = 0.0;
	}

	if (tof_dtu < 0.0) {
		int32_t tof_milli = static_cast<int32_t>((-tof_dtu * 1000.0) + 0.5);

		printk("ANCHOR: negative ToF tof_dtu=-%d.%03d\n",
		       tof_milli / 1000, tof_milli % 1000);
		return -1.0;
	}

	return tof_dtu * DW1000_TIME_UNITS * SPEED_OF_LIGHT_M_S;
}

static void print_distance(double distance_m)
{
	if (distance_m < 0.0) {
		printk("distance: invalid negative value\n");
		return;
	}

	int32_t mm = static_cast<int32_t>(distance_m * 1000.0 + 0.5);
	int32_t whole = mm / 1000;
	int32_t frac = mm % 1000;

	printk("distance=%d.%03d m\n", whole, frac);
}
#endif

#if ANCHOR_MODE
static void anchor_rx_loop(void)
{
	uint8_t frame[RX_BUFFER_SIZE] = {0};
	size_t frame_len = 0U;

	while (true) {
		int ret;
		uint64_t resp_tx_ts = 0U;
		uint64_t final_rx_ts = 0U;
		uint64_t poll_tx_ts_tag = 0U;
		uint64_t resp_rx_ts_tag = 0U;
		uint64_t final_tx_ts_tag = 0U;
		double distance_m;

		dw1000_disable_txrx();
		dw1000_enable_rx(0);

		ret = dw1000_wait_for_rx_frame(frame, &frame_len, 1000U);
		if (ret < 0) {
			continue;
		}

		if (frame_len < POLL_FRAME_LEN) {
			printk("ANCHOR: short POLL len=%u\n", static_cast<unsigned int>(frame_len));
			continue;
		}

		if (frame[FRAME_TYPE_INDEX] != POLL_MSG) {
			printk("ANCHOR: ignored non-POLL type=0x%02x\n", frame[FRAME_TYPE_INDEX]);
			continue;
		}

		if (sys_get_le16(&frame[5]) != DW1000_ANCHOR_ADDR || sys_get_le16(&frame[7]) != DW1000_TAG_ADDR) {
			printk("ANCHOR: ignored POLL for another address\n");
			continue;
		}

		uint8_t seq = frame[2];
		uint64_t poll_rx_ts = get_rx_timestamp();

			ret = send_response(seq, poll_rx_ts);
			if (ret < 0) {
				printk("ANCHOR: send_response failed: %d\n", ret);
				continue;
			}

			resp_tx_ts = get_tx_timestamp();

			ret = wait_for_final(seq, &final_rx_ts, &poll_tx_ts_tag, &resp_rx_ts_tag, &final_tx_ts_tag);
			if (ret < 0) {
				continue;
			}

			printk("ANCHOR: received POLL seq=%u poll_rx_ts=%llu resp_tx_ts=%llu\n",
			       seq, poll_rx_ts, resp_tx_ts);

		distance_m = calculate_distance(poll_tx_ts_tag,
					       resp_rx_ts_tag,
					       final_tx_ts_tag,
					       poll_rx_ts,
					       resp_tx_ts,
					       final_rx_ts);
		printk("ANCHOR: Ra=%llu Rb=%llu Da=%llu Db=%llu\n",
		       dw1000_timestamp_diff(resp_rx_ts_tag, poll_tx_ts_tag),
		       dw1000_timestamp_diff(final_rx_ts, resp_tx_ts),
		       dw1000_timestamp_diff(final_tx_ts_tag, resp_rx_ts_tag),
		       dw1000_timestamp_diff(resp_tx_ts, poll_rx_ts));
		if (distance_m >= 0.0) {
			printk("ANCHOR: ");
			print_distance(distance_m);
		} else {
			printk("ANCHOR: invalid distance result\n");
		}
	}
}
#endif

} /* namespace */

int main(void)
{
	int ret = dw1000_init();

	if (ret < 0) {
		printk("DW1000 initialization failed: %d\n", ret);
		return 0;
	}

#if TAG_MODE
	while (true) {
		uint8_t seq = 0U;
		uint64_t poll_tx_ts = 0U;
		uint64_t resp_rx_ts = 0U;
		uint64_t final_tx_ts = 0U;

		gpio_pin_toggle_dt(&led);

		ret = send_poll(&seq, &poll_tx_ts);
		if (ret == 0) {
			ret = wait_for_response(seq, &resp_rx_ts);
		}

		if (ret == 0) {
			ret = send_final(seq, poll_tx_ts, resp_rx_ts, &final_tx_ts);
		}

		if (ret == 0) {
			printk("TAG: DS-TWR exchange complete seq=%u poll_tx=%llu resp_rx=%llu final_tx=%llu\n",
			       seq, poll_tx_ts, resp_rx_ts, final_tx_ts);
		}

		k_sleep(K_MSEC(POLL_PERIOD_MS));
	}
#else
	gpio_pin_set_dt(&led, 1);
	anchor_rx_loop();
#endif

	return 0;
}
