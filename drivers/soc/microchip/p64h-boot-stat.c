// SPDX-License-Identifier: GPL-2.0
/*
 * Microchip PIC64-HPSC Application Cluster boot status driver
 *
 * Reports Linux boot progress by asking M-mode firmware (OpenSBI) to set
 * the partition's supervisor and user-space boot status bits in its APP_STAT
 * registers through the PIC64-HPSC SBI extension. The hardware includes these
 * bits in the code driven on the device BOOT_STAT[5:0] pins for external
 * monitors, and System Controller firmware can monitor APP_STAT to check
 * that the partition is alive. S-mode cannot write the APP_STAT registers
 * itself, and the ecall keeps the register addresses and the partition's
 * core layout in firmware.
 *
 * Copyright (c) 2026 Microchip Technology Inc.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/device.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/kstrtox.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/sysfs.h>
#include <asm/sbi.h>

#define P64H_SBI_EXT_BOOT_STAT		(SBI_EXT_EXPERIMENTAL_START | 0x503634)
#define P64H_SBI_FID_BOOT_STATUS_SET	0x0

/* a0 of BOOT_STATUS_SET; matches enum p64h_boot_stat_stage in OpenSBI. */
enum p64h_boot_stat_stage {
	P64H_BOOT_STAT_BOOTLOADER = 0,
	P64H_BOOT_STAT_HYPERVISOR = 1,
	P64H_BOOT_STAT_SUPERVISOR = 2,
	P64H_BOOT_STAT_USER = 3,
};

static bool p64h_boot_stat_present;

/*
 * The ecall sets one bit for the whole partition, regardless of which hart
 * traps. One call per stage is enough.
 */
static int p64h_boot_stat_set_stage(enum p64h_boot_stat_stage stage,
				    long *sbi_error)
{
	struct sbiret ret = sbi_ecall(P64H_SBI_EXT_BOOT_STAT,
				      P64H_SBI_FID_BOOT_STATUS_SET,
				      stage, 0, 0, 0, 0, 0);

	*sbi_error = ret.error;

	/* Not sbi_err_map_linux_errno(): -ENOTSUPP is kernel-internal. */
	switch (ret.error) {
	case SBI_SUCCESS:
		return 0;
	case SBI_ERR_INVALID_PARAM:
		return -EINVAL;
	case SBI_ERR_NOT_SUPPORTED:
		return -EOPNOTSUPP;
	default:
		return -EIO;
	}
}

static ssize_t user_boot_completed_store(struct device *dev,
					 struct device_attribute *attr,
					 const char *buf, size_t count)
{
	long sbi_error;
	bool set;
	int ret;

	ret = kstrtobool(buf, &set);
	if (ret) {
		dev_dbg(dev, "invalid boolean value: %pe\n", ERR_PTR(ret));
		return ret;
	}
	if (!set) {
		dev_dbg(dev, "false value rejected\n");
		return -EINVAL;
	}

	ret = p64h_boot_stat_set_stage(P64H_BOOT_STAT_USER, &sbi_error);
	if (ret == -EOPNOTSUPP) {
		dev_info_once(dev, "user boot status not enabled by firmware (SBI error %ld)\n",
			      sbi_error);
		return ret;
	}
	if (ret) {
		dev_err_ratelimited(dev, "failed to set user boot status: %pe (SBI error %ld)\n",
				    ERR_PTR(ret), sbi_error);
		return ret;
	}

	return count;
}
static DEVICE_ATTR_WO(user_boot_completed);

static struct attribute *p64h_boot_stat_attrs[] = {
	&dev_attr_user_boot_completed.attr,
	NULL,
};
ATTRIBUTE_GROUPS(p64h_boot_stat);

static int p64h_boot_stat_probe(struct platform_device *pdev)
{
	if (sbi_probe_extension(P64H_SBI_EXT_BOOT_STAT) <= 0)
		return dev_warn_probe(&pdev->dev, -ENODEV,
				      "PIC64-HPSC SBI extension not found, boot status not reported\n");

	p64h_boot_stat_present = true;
	return 0;
}

static const struct of_device_id p64h_boot_stat_of_match[] = {
	{ .compatible = "microchip,pic64hpsc-boot-stat" },
	{ }
};

static struct platform_driver p64h_boot_stat_driver = {
	.probe = p64h_boot_stat_probe,
	.driver = {
		.name = "p64h-boot-stat",
		.of_match_table = p64h_boot_stat_of_match,
		.dev_groups = p64h_boot_stat_groups,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(p64h_boot_stat_driver);

/*
 * Supervisor boot means that built-in driver probing has finished, including
 * deferred and asynchronous probes, not that every probe succeeded: a failed or
 * still-deferred device does not hold the bit back. Hence a late_initcall_sync
 * after wait_for_device_probe() rather than probe.
 * OpenSBI returns SBI_ERR_NOT_SUPPORTED when it does not implement
 * BOOT_STATUS_SET or the node does not list the supervisor stage; boot goes on
 * either way.
 */
static int __init p64h_boot_stat_supervisor_done(void)
{
	long sbi_error;
	int ret;

	wait_for_device_probe();

	if (!p64h_boot_stat_present)
		return 0;

	ret = p64h_boot_stat_set_stage(P64H_BOOT_STAT_SUPERVISOR, &sbi_error);
	if (ret == -EOPNOTSUPP)
		pr_info("supervisor boot status not enabled by firmware (SBI error %ld)\n",
			sbi_error);
	else if (ret)
		pr_err("failed to set supervisor boot status: %pe (SBI error %ld)\n",
		       ERR_PTR(ret), sbi_error);

	return 0;
}
late_initcall_sync(p64h_boot_stat_supervisor_done);
