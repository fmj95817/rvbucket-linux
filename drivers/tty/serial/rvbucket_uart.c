// SPDX-License-Identifier: GPL-2.0
/*
 * RVBucket UART driver.
 */

#include <linux/console.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/serial_core.h>
#include <linux/tty_flip.h>

#define RVBUCKET_UART_NAME		"ttyRVB"
#define RVBUCKET_UART_NR_PORTS		1

#define RVBUCKET_UART_REG_TX		0x04
#define RVBUCKET_UART_REG_RX		0x08
#define RVBUCKET_UART_REG_STS		0x0c
#define RVBUCKET_UART_STS_RX_VALID	BIT(0)

struct rvbucket_uart {
	struct uart_port port;
};

static struct rvbucket_uart rvbucket_ports[RVBUCKET_UART_NR_PORTS];
static struct uart_driver rvbucket_uart_driver;

static inline u32 rvbucket_uart_read(struct uart_port *port, u32 reg)
{
	return readl(port->membase + reg);
}

static inline void rvbucket_uart_write(struct uart_port *port, u32 reg, u32 val)
{
	writel(val, port->membase + reg);
}

static void rvbucket_uart_putc(struct uart_port *port, unsigned char ch)
{
	rvbucket_uart_write(port, RVBUCKET_UART_REG_TX, ch);
}

static void rvbucket_uart_rx(struct uart_port *port)
{
	struct tty_port *tport = &port->state->port;

	while (rvbucket_uart_read(port, RVBUCKET_UART_REG_STS) &
	       RVBUCKET_UART_STS_RX_VALID) {
		unsigned char ch;

		ch = rvbucket_uart_read(port, RVBUCKET_UART_REG_RX) & 0xff;
		port->icount.rx++;

		if (!uart_handle_sysrq_char(port, ch))
			tty_insert_flip_char(tport, ch, TTY_NORMAL);
	}

	tty_flip_buffer_push(tport);
}

static void rvbucket_uart_tx(struct uart_port *port)
{
	struct tty_port *tport = &port->state->port;
	unsigned char ch;

	if (port->x_char) {
		rvbucket_uart_putc(port, port->x_char);
		port->icount.tx++;
		port->x_char = 0;
	}

	if (uart_tx_stopped(port))
		return;

	while (uart_fifo_get(port, &ch)) {
		rvbucket_uart_putc(port, ch);
		port->icount.tx++;
	}

	if (kfifo_len(&tport->xmit_fifo) < WAKEUP_CHARS)
		uart_write_wakeup(port);
}

static irqreturn_t rvbucket_uart_irq(int irq, void *data)
{
	struct uart_port *port = data;
	unsigned long flags;
	u32 status;

	uart_port_lock_irqsave(port, &flags);
	status = rvbucket_uart_read(port, RVBUCKET_UART_REG_STS);
	if (status & RVBUCKET_UART_STS_RX_VALID)
		rvbucket_uart_rx(port);
	uart_port_unlock_irqrestore(port, flags);

	return IRQ_RETVAL(status & RVBUCKET_UART_STS_RX_VALID);
}

static unsigned int rvbucket_uart_tx_empty(struct uart_port *port)
{
	return TIOCSER_TEMT;
}

static void rvbucket_uart_set_mctrl(struct uart_port *port, unsigned int mctrl)
{
}

static unsigned int rvbucket_uart_get_mctrl(struct uart_port *port)
{
	return TIOCM_CAR | TIOCM_CTS | TIOCM_DSR;
}

static void rvbucket_uart_stop_tx(struct uart_port *port)
{
}

static void rvbucket_uart_start_tx(struct uart_port *port)
{
	rvbucket_uart_tx(port);
}

static void rvbucket_uart_stop_rx(struct uart_port *port)
{
}

static int rvbucket_uart_startup(struct uart_port *port)
{
	if (!port->irq)
		return 0;

	return request_irq(port->irq, rvbucket_uart_irq, 0, "rvbucket-uart", port);
}

static void rvbucket_uart_shutdown(struct uart_port *port)
{
	if (port->irq)
		free_irq(port->irq, port);
}

static void rvbucket_uart_set_termios(struct uart_port *port,
				      struct ktermios *new,
				      const struct ktermios *old)
{
	unsigned int baud;

	baud = uart_get_baud_rate(port, new, old, 0, 115200);
	uart_update_timeout(port, new->c_cflag, baud);
}

static const char *rvbucket_uart_type(struct uart_port *port)
{
	return "rvbucket-uart";
}

static void rvbucket_uart_config_port(struct uart_port *port, int flags)
{
	port->type = PORT_UNKNOWN + 1;
}

static int rvbucket_uart_verify_port(struct uart_port *port,
				     struct serial_struct *ser)
{
	return 0;
}

static const struct uart_ops rvbucket_uart_ops = {
	.tx_empty	= rvbucket_uart_tx_empty,
	.set_mctrl	= rvbucket_uart_set_mctrl,
	.get_mctrl	= rvbucket_uart_get_mctrl,
	.stop_tx	= rvbucket_uart_stop_tx,
	.start_tx	= rvbucket_uart_start_tx,
	.stop_rx	= rvbucket_uart_stop_rx,
	.startup	= rvbucket_uart_startup,
	.shutdown	= rvbucket_uart_shutdown,
	.set_termios	= rvbucket_uart_set_termios,
	.type		= rvbucket_uart_type,
	.config_port	= rvbucket_uart_config_port,
	.verify_port	= rvbucket_uart_verify_port,
};

#ifdef CONFIG_SERIAL_RVBUCKET_CONSOLE
static void rvbucket_uart_console_write(struct console *co, const char *s,
					unsigned int count)
{
	struct uart_port *port = &rvbucket_ports[co->index].port;
	unsigned long flags;

	uart_port_lock_irqsave(port, &flags);
	uart_console_write(port, s, count, rvbucket_uart_putc);
	uart_port_unlock_irqrestore(port, flags);
}

static int __init rvbucket_uart_console_setup(struct console *co, char *options)
{
	struct uart_port *port;

	if (co->index < 0)
		co->index = 0;
	if (co->index >= RVBUCKET_UART_NR_PORTS)
		return -ENODEV;

	port = &rvbucket_ports[co->index].port;
	if (!port->membase)
		return -ENODEV;

	return uart_set_options(port, co, 115200, 'n', 8, 'n');
}

static struct console rvbucket_uart_console = {
	.name	= RVBUCKET_UART_NAME,
	.write	= rvbucket_uart_console_write,
	.device	= uart_console_device,
	.setup	= rvbucket_uart_console_setup,
	.flags	= CON_PRINTBUFFER,
	.index	= -1,
	.data	= &rvbucket_uart_driver,
};
#define RVBUCKET_UART_CONSOLE	(&rvbucket_uart_console)
#else
#define RVBUCKET_UART_CONSOLE	NULL
#endif

static struct uart_driver rvbucket_uart_driver = {
	.owner		= THIS_MODULE,
	.driver_name	= "rvbucket-uart",
	.dev_name	= RVBUCKET_UART_NAME,
	.major		= 0,
	.minor		= 0,
	.nr		= RVBUCKET_UART_NR_PORTS,
	.cons		= RVBUCKET_UART_CONSOLE,
};

static int rvbucket_uart_probe(struct platform_device *pdev)
{
	struct uart_port *port = &rvbucket_ports[0].port;
	struct resource *res;
	int irq;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -ENODEV;

	port->mapbase = res->start;
	port->membase = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(port->membase))
		return PTR_ERR(port->membase);

	port->dev = &pdev->dev;
	irq = platform_get_irq_optional(pdev, 0);
	port->irq = irq < 0 ? 0 : irq;
	port->iotype = UPIO_MEM;
	port->fifosize = 1;
	port->flags = UPF_BOOT_AUTOCONF;
	port->line = 0;
	port->ops = &rvbucket_uart_ops;
	port->uartclk = 115200;

	platform_set_drvdata(pdev, port);
	return uart_add_one_port(&rvbucket_uart_driver, port);
}

static void rvbucket_uart_remove(struct platform_device *pdev)
{
	struct uart_port *port = platform_get_drvdata(pdev);

	uart_remove_one_port(&rvbucket_uart_driver, port);
}

static const struct of_device_id rvbucket_uart_of_match[] = {
	{ .compatible = "rvbucket,uart" },
	{ }
};
MODULE_DEVICE_TABLE(of, rvbucket_uart_of_match);

static struct platform_driver rvbucket_uart_platform_driver = {
	.probe	= rvbucket_uart_probe,
	.remove	= rvbucket_uart_remove,
	.driver	= {
		.name		= "rvbucket-uart",
		.of_match_table	= rvbucket_uart_of_match,
	},
};

static int __init rvbucket_uart_init(void)
{
	int ret;

	ret = uart_register_driver(&rvbucket_uart_driver);
	if (ret)
		return ret;

	ret = platform_driver_register(&rvbucket_uart_platform_driver);
	if (ret)
		uart_unregister_driver(&rvbucket_uart_driver);

	return ret;
}
module_init(rvbucket_uart_init);

static void __exit rvbucket_uart_exit(void)
{
	platform_driver_unregister(&rvbucket_uart_platform_driver);
	uart_unregister_driver(&rvbucket_uart_driver);
}
module_exit(rvbucket_uart_exit);

MODULE_DESCRIPTION("RVBucket UART driver");
MODULE_LICENSE("GPL");
