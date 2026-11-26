// SPDX-License-Identifier: GPL-2.0
/*
 * MT6375 combined module: core I2C MFD, ADC, AUXADC and charger drivers
 * linked into a single mt6375.ko.
 */
#include <linux/module.h>

int mt6375_mfd_init(void);
void mt6375_mfd_exit(void);
int mt6375_adc_init(void);
void mt6375_adc_exit(void);
int mt6375_auxadc_init(void);
void mt6375_auxadc_exit(void);
int mt6375_charger_init(void);
void mt6375_charger_exit(void);

static int __init mt6375_init(void)
{
	int ret;

	ret = mt6375_mfd_init();
	if (ret)
		return ret;

	ret = mt6375_adc_init();
	if (ret)
		goto err_adc;

	ret = mt6375_auxadc_init();
	if (ret)
		goto err_auxadc;

	ret = mt6375_charger_init();
	if (ret)
		goto err_charger;

	return 0;

err_charger:
	mt6375_auxadc_exit();
err_auxadc:
	mt6375_adc_exit();
err_adc:
	mt6375_mfd_exit();
	return ret;
}
module_init(mt6375_init);

static void __exit mt6375_exit(void)
{
	mt6375_charger_exit();
	mt6375_auxadc_exit();
	mt6375_adc_exit();
	mt6375_mfd_exit();
}
module_exit(mt6375_exit);

MODULE_AUTHOR("ChiYuan Huang <cy_huang@richtek.com>");
MODULE_AUTHOR("ShuFan Lee <shufan_lee@richtek.com>");
MODULE_DESCRIPTION("MT6375 Core, ADC, AUXADC and Charger Driver");
MODULE_LICENSE("GPL v2");
