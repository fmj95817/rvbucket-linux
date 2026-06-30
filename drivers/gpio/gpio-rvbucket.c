// SPDX-License-Identifier: GPL-2.0
/*
 * RVBucket GPIO driver.
 */

#include <linux/bits.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/driver.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <linux/types.h>

#define RVBUCKET_GPIO_PINS		24

#define RVBUCKET_GPIO_REG_OUT		0x00
#define RVBUCKET_GPIO_REG_MODE_LO	0x04
#define RVBUCKET_GPIO_REG_MODE_HI	0x08

#define RVBUCKET_GPIO_MODE_OUT		0
#define RVBUCKET_GPIO_MODE_IN		1
#define RVBUCKET_GPIO_MODE_IN_IRQ	2

struct rvbucket_gpio {
	struct gpio_chip gc;
	void __iomem *base;
	int irq;
	spinlock_t lock;
	u32 mode_lo;
	u32 mode_hi;
};

static inline u32 rvbucket_gpio_read(struct rvbucket_gpio *gpio, u32 reg)
{
	return readl(gpio->base + reg);
}

static inline void rvbucket_gpio_write(struct rvbucket_gpio *gpio,
				       u32 reg, u32 val)
{
	writel(val, gpio->base + reg);
}

static u32 rvbucket_gpio_pin_mode(struct rvbucket_gpio *gpio, u32 pin)
{
	u32 reg = pin < 16 ? gpio->mode_lo : gpio->mode_hi;
	u32 shift = (pin & 0xf) * 2;

	return (reg >> shift) & 0x3;
}

static void rvbucket_gpio_set_mode(struct rvbucket_gpio *gpio, u32 pin, u32 mode)
{
	u32 *regp = pin < 16 ? &gpio->mode_lo : &gpio->mode_hi;
	u32 shift = (pin & 0xf) * 2;

	*regp &= ~(0x3u << shift);
	*regp |= (mode & 0x3u) << shift;

	if (pin < 16)
		rvbucket_gpio_write(gpio, RVBUCKET_GPIO_REG_MODE_LO, gpio->mode_lo);
	else
		rvbucket_gpio_write(gpio, RVBUCKET_GPIO_REG_MODE_HI, gpio->mode_hi);
}

static int rvbucket_gpio_get_direction(struct gpio_chip *gc, unsigned int offset)
{
	struct rvbucket_gpio *gpio = gpiochip_get_data(gc);
	u32 mode = rvbucket_gpio_pin_mode(gpio, offset);

	return mode == RVBUCKET_GPIO_MODE_OUT ? GPIO_LINE_DIRECTION_OUT :
						 GPIO_LINE_DIRECTION_IN;
}

static int rvbucket_gpio_direction_input(struct gpio_chip *gc, unsigned int offset)
{
	struct rvbucket_gpio *gpio = gpiochip_get_data(gc);
	unsigned long flags;

	spin_lock_irqsave(&gpio->lock, flags);
	rvbucket_gpio_set_mode(gpio, offset, RVBUCKET_GPIO_MODE_IN);
	spin_unlock_irqrestore(&gpio->lock, flags);

	return 0;
}

static int rvbucket_gpio_direction_output(struct gpio_chip *gc, unsigned int offset,
					  int value)
{
	struct rvbucket_gpio *gpio = gpiochip_get_data(gc);
	unsigned long flags;

	spin_lock_irqsave(&gpio->lock, flags);
	rvbucket_gpio_set_mode(gpio, offset, RVBUCKET_GPIO_MODE_OUT);

	gc->set(gc, offset, value);
	spin_unlock_irqrestore(&gpio->lock, flags);

	return 0;
}

static int rvbucket_gpio_get(struct gpio_chip *gc, unsigned int offset)
{
	struct rvbucket_gpio *gpio = gpiochip_get_data(gc);
	u32 val;

	val = rvbucket_gpio_read(gpio, RVBUCKET_GPIO_REG_OUT);

	return !!(val & BIT(offset));
}

static void rvbucket_gpio_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct rvbucket_gpio *gpio = gpiochip_get_data(gc);
	unsigned long flags;
	u32 val;

	spin_lock_irqsave(&gpio->lock, flags);
	val = rvbucket_gpio_read(gpio, RVBUCKET_GPIO_REG_OUT);
	if (value)
		val |= BIT(offset);
	else
		val &= ~BIT(offset);
	rvbucket_gpio_write(gpio, RVBUCKET_GPIO_REG_OUT, val);
	spin_unlock_irqrestore(&gpio->lock, flags);
}

static irqreturn_t rvbucket_gpio_irq_handler(int irq, void *data)
{
	return IRQ_RETVAL(1);
}

static void rvbucket_gpio_irq_mask(struct irq_data *d)
{
}

static void rvbucket_gpio_irq_unmask(struct irq_data *d)
{
}

static int rvbucket_gpio_irq_set_type(struct irq_data *d, unsigned int type)
{
	return 0;
}

static const struct irq_chip rvbucket_gpio_irq_chip = {
	.name		= "rvbucket-gpio",
	.irq_mask	= rvbucket_gpio_irq_mask,
	.irq_unmask	= rvbucket_gpio_irq_unmask,
	.irq_set_type	= rvbucket_gpio_irq_set_type,
};

static int rvbucket_gpio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rvbucket_gpio *gpio;
	struct gpio_irq_chip *girq;
	int irq, ret;

	gpio = devm_kzalloc(dev, sizeof(*gpio), GFP_KERNEL);
	if (!gpio)
		return -ENOMEM;

	gpio->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(gpio->base))
		return PTR_ERR(gpio->base);

	spin_lock_init(&gpio->lock);

	/* read current mode registers from hardware */
	gpio->mode_lo = rvbucket_gpio_read(gpio, RVBUCKET_GPIO_REG_MODE_LO);
	gpio->mode_hi = rvbucket_gpio_read(gpio, RVBUCKET_GPIO_REG_MODE_HI);

	gpio->gc.label		= "rvbucket-gpio";
	gpio->gc.parent		= dev;
	gpio->gc.owner		= THIS_MODULE;
	gpio->gc.get_direction	= rvbucket_gpio_get_direction;
	gpio->gc.direction_input = rvbucket_gpio_direction_input;
	gpio->gc.direction_output = rvbucket_gpio_direction_output;
	gpio->gc.get		= rvbucket_gpio_get;
	gpio->gc.set		= rvbucket_gpio_set;
	gpio->gc.base		= -1;
	gpio->gc.ngpio		= RVBUCKET_GPIO_PINS;

	irq = platform_get_irq_optional(pdev, 0);
	if (irq > 0) {
		gpio->irq = irq;

		ret = devm_request_irq(dev, irq, rvbucket_gpio_irq_handler,
				       IRQF_SHARED, "rvbucket-gpio", gpio);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request IRQ %d\n", irq);

		girq = &gpio->gc.irq;
		girq->chip	= (struct irq_chip *)&rvbucket_gpio_irq_chip;
		girq->parent_handler = NULL;
		girq->num_parents	= 0;
		girq->parents		= NULL;
		girq->default_type	= IRQ_TYPE_NONE;
		girq->handler		= handle_simple_irq;
	}

	ret = devm_gpiochip_add_data(dev, &gpio->gc, gpio);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add gpiochip\n");

	platform_set_drvdata(pdev, gpio);

	dev_info(dev, "RVBucket GPIO registered (%d pins)\n", RVBUCKET_GPIO_PINS);
	return 0;
}

static const struct of_device_id rvbucket_gpio_of_match[] = {
	{ .compatible = "rvbucket,gpio" },
	{ }
};
MODULE_DEVICE_TABLE(of, rvbucket_gpio_of_match);

static struct platform_driver rvbucket_gpio_driver = {
	.probe	= rvbucket_gpio_probe,
	.driver	= {
		.name		= "rvbucket-gpio",
		.of_match_table	= rvbucket_gpio_of_match,
	},
};
module_platform_driver(rvbucket_gpio_driver);

MODULE_DESCRIPTION("RVBucket GPIO driver");
MODULE_LICENSE("GPL");
