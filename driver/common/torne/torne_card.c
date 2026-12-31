// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sony CECH-ZD1 J のカード UART レジスター層。
 * UART のレジスター配置と設定値は torne_drv の GPL-2.0-only 実装に基づく。
 * カードの検出、リセット、電源断は機種で異なるため、driver/common/mb86 が担当する。
 * ATR と T=1 状態機械は全機種共通の host/core/smart_card.cpp が担当する。
 */
#include "torne_card.h"

#define CARD_BAUD 0xfea008
#define CARD_SEND 0xfea00c
#define CARD_CONTROL 0xfea010
#define CARD_FIFO 0xfea014
#define CARD_IRQ 0xfea01c
#define CARD_CWT 0xfea020
#define CARD_BWT 0xfea024
#define CARD_TX 0xfea028
#define CARD_RX 0xfea02c
#define CARD_SENT_LRC 0xfea038
#define CARD_RECV_LRC 0xfea03c
#define CARD_IO_DEFAULT_TIMEOUT_MS 1000U

struct card_speed {
	u32 rate;
	u32 baud;
	u32 cwt;
	u32 bwt;
	u32 control;
};

static const struct card_speed card_speeds[] = {
	{ 9600, 0xba7f, 9600, 0, 0 },
	{ 19200, 0x5d5d, 107, 36559, 1u << 16 },
	{ 38400, 0x2eae, 107, 0xffff, 1u << 16 },
};

static int port_valid(const struct torne_card_port *port)
{
	return port && port->ops && port->ops->read32 && port->ops->write32 &&
		port->ops->sleep_ms && port->ops->now_ms &&
		(!!port->ops->lock == !!port->ops->unlock);
}

static int begin_io(struct torne_card_port *port)
{
	return port->ops->lock ? port->ops->lock(port->context) : 0;
}

static void end_io(struct torne_card_port *port)
{
	if (port->ops->unlock)
		port->ops->unlock(port->context);
}

static int set_timeout(struct torne_card_port *port, unsigned int timeout_ms)
{
	if (!port_valid(port) || !timeout_ms)
		return -EINVAL;
	port->deadline_ms = port->ops->now_ms(port->context) + timeout_ms;
	return 0;
}

static int remaining_timeout(struct torne_card_port *port, unsigned int *timeout_ms)
{
	const u64 now = port->ops->now_ms(port->context);
	u64 remaining;

	if (now >= port->deadline_ms)
		return -ETIMEDOUT;
	remaining = port->deadline_ms - now;
	*timeout_ms = remaining > (u64)~0u ? (unsigned int)~0u : (unsigned int)remaining;
	return *timeout_ms ? 0 : -ETIMEDOUT;
}

static int read_reg(struct torne_card_port *port, u32 address, u32 *value)
{
	unsigned int timeout_ms;
	int ret = begin_io(port);

	if (ret)
		return ret;
	ret = remaining_timeout(port, &timeout_ms);
	if (!ret)
		ret = port->ops->read32(port->context, address, value, timeout_ms);
	if (!ret && port->ops->now_ms(port->context) >= port->deadline_ms)
		ret = -ETIMEDOUT;
	end_io(port);
	return ret;
}

static int write_reg(struct torne_card_port *port, u32 address, u32 value)
{
	unsigned int timeout_ms;
	int ret = begin_io(port);

	if (ret)
		return ret;
	ret = remaining_timeout(port, &timeout_ms);
	if (!ret)
		ret = port->ops->write32(port->context, address, value, timeout_ms);
	if (!ret && port->ops->now_ms(port->context) >= port->deadline_ms)
		ret = -ETIMEDOUT;
	end_io(port);
	return ret;
}

void torne_card_port_init(struct torne_card_port *port,
			  const struct torne_card_io_ops *ops, void *context)
{
	if (!port)
		return;
	port->ops = ops;
	port->context = context;
	port->deadline_ms = ops && ops->now_ms ?
		ops->now_ms(context) + CARD_IO_DEFAULT_TIMEOUT_MS : 0;
}

int torne_card_port_set_timeout(struct torne_card_port *port, unsigned int timeout_ms)
{
	return set_timeout(port, timeout_ms);
}

int torne_card_set_baudrate(struct torne_card_port *port, u32 baudrate)
{
	unsigned int index;
	int ret;

	if (!port_valid(port))
		return -EINVAL;
	for (index = 0; index < sizeof(card_speeds) / sizeof(card_speeds[0]); ++index)
		if (card_speeds[index].rate == baudrate)
			break;
	if (index == sizeof(card_speeds) / sizeof(card_speeds[0]))
		return -EINVAL;

	ret = write_reg(port, CARD_BAUD, card_speeds[index].baud);
	if (!ret)
		ret = write_reg(port, CARD_CONTROL, card_speeds[index].control);
	if (!ret)
		ret = write_reg(port, CARD_CWT, card_speeds[index].cwt);
	if (!ret)
		ret = write_reg(port, CARD_BWT, card_speeds[index].bwt);
	return ret;
}

int torne_card_rx_ready(struct torne_card_port *port, bool *ready)
{
	u32 fifo = 0;
	int ret;

	if (!port_valid(port) || !ready)
		return -EINVAL;
	*ready = false;
	ret = read_reg(port, CARD_FIFO, &fifo);
	if (!ret)
		*ready = (fifo >> 16) != 0;
	return ret;
}

int torne_card_read(struct torne_card_port *port, u8 *data, u8 *length)
{
	u32 fifo = 0;
	unsigned int capacity, count, index;
	int ret;

	if (!port_valid(port) || !data || !length || !*length)
		return -EINVAL;
	capacity = *length;
	*length = 0;
	ret = read_reg(port, CARD_FIFO, &fifo);
	count = (fifo >> 16) < capacity ? fifo >> 16 : capacity;
	for (index = 0; !ret && index < count; ++index) {
		u32 value = 0;
		ret = read_reg(port, CARD_RX, &value);
		if (!ret)
			data[index] = (u8)value;
	}
	if (!ret)
		*length = (u8)count;
	return ret;
}

int torne_card_write(struct torne_card_port *port, const u8 *data, u16 length)
{
	unsigned int index;
	int ret;

	if (!port_valid(port) || !data || !length || length > 255)
		return -EINVAL;
	ret = write_reg(port, CARD_RECV_LRC, 0);
	if (!ret)
		ret = write_reg(port, CARD_SENT_LRC, 0);
	for (index = 0; !ret && index < length; ++index)
		ret = write_reg(port, CARD_TX, data[index]);
	if (!ret)
		ret = write_reg(port, CARD_IRQ, 0x3ff);
	if (!ret)
		ret = write_reg(port, CARD_CONTROL, 0x200);
	if (!ret)
		ret = write_reg(port, CARD_SEND, 1);
	return ret;
}
