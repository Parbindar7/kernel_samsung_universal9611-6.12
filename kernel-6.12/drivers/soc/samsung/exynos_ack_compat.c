// SPDX-License-Identifier: GPL-2.0
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/kprobes.h>
#include <linux/fs.h>
#include <linux/cpuidle.h>
#include <linux/cpu_pm.h>
#include <linux/suspend.h>
#include <linux/umh.h>
#include <linux/device.h>
#include <sound/pcm.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>
#include <sound/soc-dapm.h>
#include <media/videobuf2-core.h>
#include <uapi/linux/videodev2.h>
#include <trace/hooks/vb2.h>

static void ack_vb2_plane_fill_v4l2_plane(void *data,
					  struct vb2_plane *vb2_plane,
					  struct v4l2_plane *v4l2_plane)
{
	vb2_plane->data_offset = v4l2_plane->data_offset;
}

struct devfreq_governor;

static struct file *(*p_filp_open)(const char *, int, umode_t);
static int (*p_cpuidle_register)(struct cpuidle_driver *, const struct cpumask *);
static void (*p_cpuidle_unregister)(struct cpuidle_driver *);
static int (*p_cpu_pm_enter)(void);
static int (*p_cpu_pm_exit)(void);
static int (*p_devm_devfreq_add_governor)(struct device *, struct devfreq_governor *);
static void (*p_snd_pcm_lib_preallocate_free)(struct snd_pcm_substream *);
static unsigned int (*p_snd_pcm_rate_range_to_bits)(unsigned int, unsigned int);
static int (*p_is_connected_input_ep)(struct snd_soc_dapm_widget *, struct list_head *,
				      bool (*)(struct snd_soc_dapm_widget *, enum snd_soc_dapm_direction));
static int (*p_is_connected_output_ep)(struct snd_soc_dapm_widget *, struct list_head *,
				       bool (*)(struct snd_soc_dapm_widget *, enum snd_soc_dapm_direction));
static long (*p_usermodehelper_read_lock_wait)(long);
static void (*p_usermodehelper_read_unlock)(void);
static int (*p_of_syscon_register_regmap)(struct device_node *, struct regmap *);
static ssize_t (*p_kernel_read)(struct file *, void *, size_t, loff_t *);
static ssize_t (*p_kernel_write)(struct file *, const void *, size_t, loff_t *);

static void *ack_resolve(const char *name)
{
	struct kprobe kp = { .symbol_name = name };
	void *addr;

	if (register_kprobe(&kp)) {
		pr_err("exynos_ack_compat: failed to resolve %s\n", name);
		return NULL;
	}
	addr = kp.addr;
	unregister_kprobe(&kp);
	return addr;
}

struct file *filp_open(const char *filename, int flags, umode_t mode)
{
	if (!p_filp_open)
		return ERR_PTR(-ENOSYS);
	return p_filp_open(filename, flags, mode);
}
EXPORT_SYMBOL(filp_open);

int cpuidle_register(struct cpuidle_driver *drv, const struct cpumask *coupled_cpus)
{
	if (!p_cpuidle_register)
		return -ENOSYS;
	return p_cpuidle_register(drv, coupled_cpus);
}
EXPORT_SYMBOL_GPL(cpuidle_register);

void cpuidle_unregister(struct cpuidle_driver *drv)
{
	if (p_cpuidle_unregister)
		p_cpuidle_unregister(drv);
}
EXPORT_SYMBOL_GPL(cpuidle_unregister);

int cpu_pm_enter(void)
{
	if (!p_cpu_pm_enter)
		return 0;
	return p_cpu_pm_enter();
}
EXPORT_SYMBOL_GPL(cpu_pm_enter);

int cpu_pm_exit(void)
{
	if (!p_cpu_pm_exit)
		return 0;
	return p_cpu_pm_exit();
}
EXPORT_SYMBOL_GPL(cpu_pm_exit);

int suspend_valid_only_mem(suspend_state_t state)
{
	return state == PM_SUSPEND_MEM;
}
EXPORT_SYMBOL_GPL(suspend_valid_only_mem);

int devm_devfreq_add_governor(struct device *dev, struct devfreq_governor *governor)
{
	if (!p_devm_devfreq_add_governor)
		return -ENOSYS;
	return p_devm_devfreq_add_governor(dev, governor);
}
EXPORT_SYMBOL_GPL(devm_devfreq_add_governor);

void snd_pcm_lib_preallocate_free(struct snd_pcm_substream *substream)
{
	if (p_snd_pcm_lib_preallocate_free)
		p_snd_pcm_lib_preallocate_free(substream);
}
EXPORT_SYMBOL_GPL(snd_pcm_lib_preallocate_free);

unsigned int snd_pcm_rate_range_to_bits(unsigned int rate_min, unsigned int rate_max)
{
	if (!p_snd_pcm_rate_range_to_bits)
		return 0;
	return p_snd_pcm_rate_range_to_bits(rate_min, rate_max);
}
EXPORT_SYMBOL_GPL(snd_pcm_rate_range_to_bits);

int snd_soc_dapm_connected_input_ep(struct snd_soc_dapm_widget *widget,
				    struct list_head *list)
{
	if (!p_is_connected_input_ep)
		return 0;
	return p_is_connected_input_ep(widget, list, NULL);
}
EXPORT_SYMBOL_GPL(snd_soc_dapm_connected_input_ep);

int snd_soc_dapm_connected_output_ep(struct snd_soc_dapm_widget *widget,
				     struct list_head *list)
{
	if (!p_is_connected_output_ep)
		return 0;
	return p_is_connected_output_ep(widget, list, NULL);
}
EXPORT_SYMBOL_GPL(snd_soc_dapm_connected_output_ep);

long usermodehelper_read_lock_wait(long timeout)
{
	if (!p_usermodehelper_read_lock_wait)
		return 0;
	return p_usermodehelper_read_lock_wait(timeout);
}
EXPORT_SYMBOL_GPL(usermodehelper_read_lock_wait);

void usermodehelper_read_unlock(void)
{
	if (p_usermodehelper_read_unlock)
		p_usermodehelper_read_unlock();
}
EXPORT_SYMBOL_GPL(usermodehelper_read_unlock);

int of_syscon_register_regmap(struct device_node *np, struct regmap *regmap)
{
	if (!p_of_syscon_register_regmap)
		return -ENOSYS;
	return p_of_syscon_register_regmap(np, regmap);
}
EXPORT_SYMBOL_GPL(of_syscon_register_regmap);

ssize_t ack_kread(struct file *file, void *buf, size_t count, loff_t *pos)
{
	if (!p_kernel_read)
		return -ENOSYS;
	return p_kernel_read(file, buf, count, pos);
}
EXPORT_SYMBOL(ack_kread);

ssize_t ack_kwrite(struct file *file, const void *buf, size_t count, loff_t *pos)
{
	if (!p_kernel_write)
		return -ENOSYS;
	return p_kernel_write(file, buf, count, pos);
}
EXPORT_SYMBOL(ack_kwrite);

static int __init exynos_ack_compat_init(void)
{
	p_filp_open = ack_resolve("filp_open");
	p_cpuidle_register = ack_resolve("cpuidle_register");
	p_cpuidle_unregister = ack_resolve("cpuidle_unregister");
	p_cpu_pm_enter = ack_resolve("cpu_pm_enter");
	p_cpu_pm_exit = ack_resolve("cpu_pm_exit");
	p_devm_devfreq_add_governor = ack_resolve("devm_devfreq_add_governor");
	p_snd_pcm_lib_preallocate_free = ack_resolve("snd_pcm_lib_preallocate_free");
	p_snd_pcm_rate_range_to_bits = ack_resolve("snd_pcm_rate_range_to_bits");
	p_is_connected_input_ep = ack_resolve("is_connected_input_ep");
	p_is_connected_output_ep = ack_resolve("is_connected_output_ep");
	p_usermodehelper_read_lock_wait = ack_resolve("usermodehelper_read_lock_wait");
	p_usermodehelper_read_unlock = ack_resolve("usermodehelper_read_unlock");
	p_of_syscon_register_regmap = ack_resolve("of_syscon_register_regmap");
	p_kernel_read = ack_resolve("kernel_read");
	p_kernel_write = ack_resolve("kernel_write");
	register_trace_android_vh_vb2_plane_fill_v4l2_plane(
		ack_vb2_plane_fill_v4l2_plane, NULL);
	pr_info("exynos_ack_compat: initialized\n");
	return 0;
}

static void __exit exynos_ack_compat_exit(void)
{
	unregister_trace_android_vh_vb2_plane_fill_v4l2_plane(
		ack_vb2_plane_fill_v4l2_plane, NULL);
}

module_init(exynos_ack_compat_init);
module_exit(exynos_ack_compat_exit);
MODULE_LICENSE("GPL");
