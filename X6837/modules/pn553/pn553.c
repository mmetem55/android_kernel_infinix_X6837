// SPDX-License-Identifier: GPL-2.0-or-later

#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/pid.h>
#include <linux/pm_wakeup.h>
#include <linux/rcupdate.h>
#include <linux/sched.h>
#include <linux/sched/signal.h>
#include <linux/semaphore.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/timer.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#define PN544_MAGIC		0xE9

#define MAX_BUFFER_SIZE		512
#define MAX_ESE_ACCESS_TIME_OUT_MS 200
#define SIG_NFC			44
#define SLM_DL_STEP_MS		100
#define ESE_LOCK_MAX_WAIT_MS	5000	/* upper bound for the timeout the caller may ask for */
#define SECURE_TIMER_MAX_MS	60000

/* ioctl numbers; the HAL passes `long` (0x4008e9NN) or uint32 (0x4004e9NN) arguments: match on the number */
#define PN_SET_PWR		0x01	/* power / download mode */
#define PN_SET_SPI_PWR		0x02	/* eSE power over SPI */
#define PN_GET_PWR_STATUS	0x03	/* read the eSE access state */
#define PN_SET_WIRED_ACCESS	0x04	/* DWP (NFCC) access to the eSE */
#define PN_SET_NFC_SERVICE_PID	0x05	/* pid signalled for eSE/SVDD protection events */
#define PN_GET_ESE_ACCESS	0x06	/* take the eSE lock (timeout in ms) */
#define PN_SET_POWER_SCHEME	0x07
#define PN_REL_SVDD_WAIT	0x08	/* NFC service finished the SVDD protection */
#define PN_SET_DWNLD_STATUS	0x09	/* JCOP download state */
#define PN_REL_DWPONOFF_WAIT	0x0A	/* NFC service finished the DWP on/off protection */
#define PN_SECURE_TIMER_SESSION	0x0B
#define PN_SET_FIRM_GPIO	0x0C	/* DWL_REQ level (Transsion extension) */

enum p61_access_state {
	P61_STATE_INVALID = 0x0000,
	P61_STATE_IDLE = 0x0100,		/* eSE is free to use */
	P61_STATE_WIRED = 0x0200,		/* eSE is accessed by DWP (NFCC) */
	P61_STATE_SPI = 0x0400,			/* eSE is accessed by SPI */
	P61_STATE_DWNLD = 0x0800,		/* NFCC firmware download in progress */
	P61_STATE_SPI_PRIO = 0x1000,		/* SPI access on priority */
	P61_STATE_SPI_PRIO_END = 0x2000,
	P61_STATE_SPI_END = 0x4000,
	P61_STATE_JCP_DWNLD = 0x8000,		/* JCOP download in progress */
	P61_STATE_SECURE_MODE = 0x100000,
	P61_STATE_SPI_SVDD_SYNC_START = 0x0001,
	P61_STATE_SPI_SVDD_SYNC_END = 0x0002,
	P61_STATE_DWP_SVDD_SYNC_START = 0x0004,
	P61_STATE_DWP_SVDD_SYNC_END = 0x0008,
};

enum chip_pwr_scheme {
	PN67T_PWR_SCHEME = 0x01,
	PN80T_LEGACY_PWR_SCHEME,
	PN80T_EXT_PMU_SCHEME,
};

enum jcop_dwnld_state {
	JCP_DWNLD_IDLE = P61_STATE_JCP_DWNLD,
	JCP_DWNLD_INIT = 0x8010,
	JCP_DWNLD_START = 0x8020,
	JCP_SPI_DWNLD_COMPLETE = 0x8040,
	JCP_DWP_DWNLD_COMPLETE = 0x8080,
};

struct pn553_dev {
	wait_queue_head_t read_wq;
	struct mutex read_mutex;
	struct i2c_client *client;
	struct miscdevice misc;

	struct gpio_desc *ven;
	struct gpio_desc *firm;
	struct gpio_desc *irq_gpio;
	struct gpio_desc *ese_pwr;	/* NULL: not wired */
	struct gpio_desc *iso_rst;	/* NULL: not wired */

	struct mutex p61_state_mutex;	/* protects p61_state and the power bookkeeping */
	unsigned int p61_state;
	bool nfc_ven_enabled;		/* VEN requested by the NFC service */
	bool spi_ven_enabled;		/* VEN requested by the SPI (eSE) driver */
	bool irq_enabled;
	bool release_read;		/* close() asks a blocked reader to leave */
	spinlock_t irq_enabled_lock;
	spinlock_t pid_lock;
	struct pid *nfc_service_pid;	/* signalled for eSE/SVDD protection events (holds a reference) */
	atomic_t in_use;		/* exclusive open: the NCI stream carries card data, only one reader */
	bool fw_onloading;		/* set by NFC_SET_PWR(5) (SLM forced download), consumed by the next read */
	enum chip_pwr_scheme pwr_scheme;
	unsigned int secure_timer_cnt;
	struct workqueue_struct *secure_timer_wq;
	struct work_struct secure_timer_work;
	struct timer_list secure_timer;

	struct semaphore ese_access_sema;
	struct semaphore svdd_sync_onoff_sema;
	struct completion dwp_onoff_sema;
};

static void pn_gpio_set(struct gpio_desc *gpio, int value)
{
	if (gpio)
		gpiod_set_raw_value_cansleep(gpio, value);
}

/* The SPI session flag keeps VEN high only when an eSE power line exists; otherwise it is bookkeeping only. */
static bool spi_holds_ven(const struct pn553_dev *pn)
{
	return pn->spi_ven_enabled && pn->ese_pwr;
}

static int pn_gpio_get(struct gpio_desc *gpio)
{
	return gpio ? gpiod_get_raw_value_cansleep(gpio) : 0;
}

/* --------------------------------------------------------------------------------------------- */
/* IRQ / read / write                                                                            */
/* --------------------------------------------------------------------------------------------- */

static void pn553_disable_irq(struct pn553_dev *pn)
{
	unsigned long flags;

	spin_lock_irqsave(&pn->irq_enabled_lock, flags);
	if (pn->irq_enabled) {
		disable_irq_nosync(pn->client->irq);
		pn->irq_enabled = false;
	}
	spin_unlock_irqrestore(&pn->irq_enabled_lock, flags);
}

static void pn553_enable_irq(struct pn553_dev *pn)
{
	unsigned long flags;

	spin_lock_irqsave(&pn->irq_enabled_lock, flags);
	if (!pn->irq_enabled) {
		pn->irq_enabled = true;
		enable_irq(pn->client->irq);
	}
	spin_unlock_irqrestore(&pn->irq_enabled_lock, flags);
}

static irqreturn_t pn553_irq_handler(int irq, void *dev_id)
{
	struct pn553_dev *pn = dev_id;

	if (device_may_wakeup(&pn->client->dev))
		pm_wakeup_dev_event(&pn->client->dev, 5000, false);
	pn553_disable_irq(pn);
	wake_up(&pn->read_wq);
	return IRQ_HANDLED;
}

static ssize_t pn553_read(struct file *filp, char __user *buf, size_t count, loff_t *offset)
{
	struct pn553_dev *pn = filp->private_data;
	u8 tmp[MAX_BUFFER_SIZE];
	int ret;

	if (!count)
		return 0;
	if (count > MAX_BUFFER_SIZE)
		count = MAX_BUFFER_SIZE;

	mutex_lock(&pn->read_mutex);
	if (!pn_gpio_get(pn->irq_gpio)) {
		if (filp->f_flags & O_NONBLOCK) {
			ret = -EAGAIN;
			goto fail;
		}
		for (;;) {
			pn553_enable_irq(pn);
			if (!pn_gpio_get(pn->irq_gpio)) {
				ret = wait_event_interruptible(pn->read_wq, !READ_ONCE(pn->irq_enabled) ||
							       READ_ONCE(pn->release_read));
				if (ret)
					goto fail;
			}
			pn553_disable_irq(pn);
			if (READ_ONCE(pn->release_read)) {	/* released by close() */
				ret = 0;
				goto fail;
			}
			if (pn_gpio_get(pn->irq_gpio))
				break;
			dev_dbg(&pn->client->dev, "spurious interrupt\n");
		}
	}

	if (READ_ONCE(pn->fw_onloading)) {	/* the read right after the SLM forced download is dropped */
		WRITE_ONCE(pn->fw_onloading, false);
		ret = -EPERM;
		goto fail;
	}

	memset(tmp, 0, count);
	ret = i2c_master_recv(pn->client, tmp, count);
	mutex_unlock(&pn->read_mutex);
	/* the controller is slow handling I2C reads */
	usleep_range(1000, 1500);
	if (ret < 0) {
		dev_err_ratelimited(&pn->client->dev, "i2c_master_recv: %d\n", ret);
		memzero_explicit(tmp, sizeof(tmp));
		return ret;
	}
	if (ret > count) {
		memzero_explicit(tmp, sizeof(tmp));
		return -EIO;
	}
	if (copy_to_user(buf, tmp, ret))
		ret = -EFAULT;
	/* NCI frames can carry card data: do not leave it on the kernel stack */
	memzero_explicit(tmp, sizeof(tmp));
	return ret;

fail:
	mutex_unlock(&pn->read_mutex);
	return ret;
}

static ssize_t pn553_write(struct file *filp, const char __user *buf, size_t count, loff_t *offset)
{
	struct pn553_dev *pn = filp->private_data;
	u8 tmp[MAX_BUFFER_SIZE];
	int ret;

	if (!count)
		return 0;
	if (count > MAX_BUFFER_SIZE)
		return -EMSGSIZE;	/* never send a silently truncated NCI frame */
	if (copy_from_user(tmp, buf, count)) {
		memzero_explicit(tmp, sizeof(tmp));
		return -EFAULT;
	}

	ret = i2c_master_send(pn->client, tmp, count);
	memzero_explicit(tmp, sizeof(tmp));
	if (ret != count)
		ret = -EIO;
	/* the controller is slow handling I2C writes */
	usleep_range(1000, 1500);
	return ret;
}

static int pn553_flush(struct file *filp, fl_owner_t id)
{
	struct pn553_dev *pn = filp->private_data;

	/* wake a reader blocked on the IRQ line so that the HAL can stop its reader thread */
	WRITE_ONCE(pn->release_read, true);
	wake_up(&pn->read_wq);
	if (mutex_lock_interruptible(&pn->read_mutex) == 0)
		mutex_unlock(&pn->read_mutex);
	WRITE_ONCE(pn->release_read, false);
	return 0;
}

/* --------------------------------------------------------------------------------------------- */
/* eSE access state                                                                              */
/* --------------------------------------------------------------------------------------------- */

static void p61_update_access_state(struct pn553_dev *pn, unsigned int state, bool set)
{
	if (!state)
		return;
	if (set) {
		if (pn->p61_state == P61_STATE_IDLE)
			pn->p61_state = P61_STATE_INVALID;
		pn->p61_state |= state;
	} else {
		pn->p61_state ^= state;
		if (!pn->p61_state)
			pn->p61_state = P61_STATE_IDLE;
	}
}

/* Signals the registered NFC service; 0 when there is nobody to signal or the signal was sent. */
static int signal_handler(struct pn553_dev *pn, unsigned int state)
{
	struct kernel_siginfo sinfo;
	struct task_struct *task;
	struct pid *pid;
	int ret;

	spin_lock(&pn->pid_lock);
	pid = get_pid(pn->nfc_service_pid);
	spin_unlock(&pn->pid_lock);
	if (!pid)
		return 0;
	memset(&sinfo, 0, sizeof(sinfo));
	sinfo.si_signo = SIG_NFC;
	sinfo.si_code = SI_QUEUE;
	sinfo.si_int = state;
	/* the held struct pid cannot be recycled for another process; only the registered service is signalled */
	rcu_read_lock();
	task = pid_task(pid, PIDTYPE_PID);
	ret = task && send_sig_info(SIG_NFC, &sinfo, task) >= 0 ? 0 : -1;
	rcu_read_unlock();
	put_pid(pid);
	return ret;
}

static bool have_service_pid(struct pn553_dev *pn)
{
	bool ret;

	spin_lock(&pn->pid_lock);
	ret = pn->nfc_service_pid;
	spin_unlock(&pn->pid_lock);
	return ret;
}

/* Only the NFC service itself may register: its own thread group id, or 0 to unregister. */
static long pn553_set_service_pid(struct pn553_dev *pn, unsigned long arg)
{
	struct pid *new = NULL, *old;

	if (arg) {
		new = find_get_pid(arg);
		if (!new || new != task_tgid(current)) {
			put_pid(new);
			return -EPERM;
		}
	}
	spin_lock(&pn->pid_lock);
	old = pn->nfc_service_pid;
	pn->nfc_service_pid = new;
	spin_unlock(&pn->pid_lock);
	put_pid(old);
	return 0;
}

static void svdd_sync_onoff(struct pn553_dev *pn, unsigned int origin)
{
	if (!have_service_pid(pn))
		return;
	if (signal_handler(pn, origin) == 0) {
		sema_init(&pn->svdd_sync_onoff_sema, 0);
		if (down_timeout(&pn->svdd_sync_onoff_sema, msecs_to_jiffies(100)))
			dev_dbg(&pn->client->dev, "svdd wait protection: timeout\n");
		msleep(10);
	}
}

static void dwp_onoff(struct pn553_dev *pn, unsigned int origin)
{
	if (!have_service_pid(pn))
		return;
	if (signal_handler(pn, origin) == 0) {
		init_completion(&pn->dwp_onoff_sema);
		if (!wait_for_completion_timeout(&pn->dwp_onoff_sema, msecs_to_jiffies(100)))
			dev_dbg(&pn->client->dev, "dwp on/off wait protection: timeout\n");
	}
}

static int get_ese_lock(struct pn553_dev *pn, unsigned long timeout_ms)
{
	timeout_ms = min_t(unsigned long, timeout_ms, ESE_LOCK_MAX_WAIT_MS);
	if (down_timeout(&pn->ese_access_sema, msecs_to_jiffies(timeout_ms))) {
		dev_dbg(&pn->client->dev, "get_ese_lock: timeout state=%x\n", pn->p61_state);
		return -EBUSY;
	}
	return 0;
}

static void release_ese_lock(struct pn553_dev *pn)
{
	up(&pn->ese_access_sema);
}

/* --------------------------------------------------------------------------------------------- */
/* secure timer / JCOP download                                                                  */
/* --------------------------------------------------------------------------------------------- */

static void secure_timer_work_fn(struct work_struct *work)
{
	struct pn553_dev *pn = container_of(work, struct pn553_dev, secure_timer_work);

	get_ese_lock(pn, MAX_ESE_ACCESS_TIME_OUT_MS);
	mutex_lock(&pn->p61_state_mutex);
	p61_update_access_state(pn, P61_STATE_SECURE_MODE, false);
	if ((pn->p61_state & (P61_STATE_SPI | P61_STATE_SPI_PRIO)) == 0) {
		pn_gpio_set(pn->ese_pwr, 0);
		usleep_range(2500, 3000);
		if (!have_service_pid(pn))
			pn_gpio_set(pn->ven, 0);
	}
	pn->secure_timer_cnt = 0;
	mutex_unlock(&pn->p61_state_mutex);
	release_ese_lock(pn);
}

static void secure_timer_cb(struct timer_list *t)
{
	struct pn553_dev *pn = from_timer(pn, t, secure_timer);

	/* the work is deferred: the eSE lock cannot be taken in timer context (and nothing may sleep here) */
	queue_work(pn->secure_timer_wq, &pn->secure_timer_work);
}

static long start_secure_timer(struct pn553_dev *pn, unsigned long ms)
{
	timer_delete(&pn->secure_timer);
	if (!ms || ms > SECURE_TIMER_MAX_MS)
		return -EINVAL;
	return mod_timer(&pn->secure_timer, jiffies + msecs_to_jiffies(ms)) ? -EINVAL : 0;
}

static long secure_timer_operation(struct pn553_dev *pn, unsigned long arg)
{
	long ret = -EINVAL;

	if (pn->pwr_scheme != PN80T_LEGACY_PWR_SCHEME)
		return ret;
	ret = start_secure_timer(pn, arg);
	if (!ret) {
		pn->secure_timer_cnt = 1;
		p61_update_access_state(pn, P61_STATE_SECURE_MODE, true);
	} else {
		pn->secure_timer_cnt = 0;
		p61_update_access_state(pn, P61_STATE_SECURE_MODE, false);
	}
	return ret;
}

static long set_jcop_download_state(struct pn553_dev *pn, unsigned long arg)
{
	unsigned int cur = pn->p61_state;
	long ret = 0;

	switch (arg) {
	case JCP_DWNLD_INIT:
		if (have_service_pid(pn))
			signal_handler(pn, JCP_DWNLD_INIT);
		else if (cur & P61_STATE_JCP_DWNLD)
			ret = -EINVAL;
		else
			p61_update_access_state(pn, P61_STATE_JCP_DWNLD, true);
		break;
	case JCP_DWNLD_START:
		if (cur & P61_STATE_JCP_DWNLD)
			ret = -EINVAL;
		else
			p61_update_access_state(pn, P61_STATE_JCP_DWNLD, true);
		break;
	case JCP_SPI_DWNLD_COMPLETE:
		if (have_service_pid(pn))
			signal_handler(pn, JCP_DWP_DWNLD_COMPLETE);
		p61_update_access_state(pn, P61_STATE_JCP_DWNLD, false);
		break;
	case JCP_DWP_DWNLD_COMPLETE:
		p61_update_access_state(pn, P61_STATE_JCP_DWNLD, false);
		break;
	default:
		ret = -EBADRQC;
	}
	return ret;
}

/* --------------------------------------------------------------------------------------------- */
/* ioctl                                                                                         */
/* --------------------------------------------------------------------------------------------- */

static int pn553_set_pwr(struct pn553_dev *pn, unsigned long arg)
{
	unsigned int cur = pn->p61_state;
	bool ext_pmu = pn->pwr_scheme == PN80T_EXT_PMU_SCHEME;

	switch (arg) {
	case 0:		/* power off */
		if (pn->firm) {
			if ((cur & (P61_STATE_WIRED | P61_STATE_SPI | P61_STATE_SPI_PRIO)) == 0)
				p61_update_access_state(pn, P61_STATE_IDLE, true);
			pn_gpio_set(pn->firm, 0);
		}
		pn->nfc_ven_enabled = false;
		/* do not change VEN when the SPI driver or a secure timer session keeps it high */
		if ((!spi_holds_ven(pn) && !pn->secure_timer_cnt) || ext_pmu)
			pn_gpio_set(pn->ven, 0);
		return 0;
	case 1:		/* power on */
		if (pn->firm) {
			if ((cur & (P61_STATE_WIRED | P61_STATE_SPI | P61_STATE_SPI_PRIO)) == 0)
				p61_update_access_state(pn, P61_STATE_IDLE, true);
			if (cur & P61_STATE_DWNLD)
				p61_update_access_state(pn, P61_STATE_DWNLD, false);
			pn_gpio_set(pn->firm, 0);
		}
		pn->nfc_ven_enabled = true;
		if (!spi_holds_ven(pn) || ext_pmu)
			pn_gpio_set(pn->ven, 1);
		return 0;
	case 2:		/* download mode */
	case 5: {	/* SLM forced download: same sequence, slower steps */
		unsigned int step = arg == 2 ? 10 : SLM_DL_STEP_MS;

		if ((cur & (P61_STATE_SPI | P61_STATE_SPI_PRIO)) && !ext_pmu)
			return -EBUSY;	/* the eSE is in use over SPI: no NFCC reset allowed */
		pn->nfc_ven_enabled = true;
		if ((!spi_holds_ven(pn) && !pn->secure_timer_cnt) || ext_pmu) {
			pn_gpio_set(pn->ven, 1);
			msleep(step);
			if (pn->firm) {
				p61_update_access_state(pn, P61_STATE_DWNLD, true);
				pn_gpio_set(pn->firm, 1);
			}
			msleep(step);
			pn_gpio_set(pn->ven, 0);
			msleep(step);
			pn_gpio_set(pn->ven, 1);
			msleep(step);
		}
		if (arg == 5)
			WRITE_ONCE(pn->fw_onloading, true);
		return 0;
	}
	case 3:		/* ISO reset of the eSE */
		if (cur & (P61_STATE_SPI | P61_STATE_SPI_PRIO))
			return -EPERM;
		if (cur & P61_STATE_WIRED)
			p61_update_access_state(pn, P61_STATE_WIRED, false);
		if (pn->iso_rst) {
			pn_gpio_set(pn->iso_rst, 0);
			msleep(50);
			pn_gpio_set(pn->iso_rst, 1);
			msleep(50);
		}
		return 0;
	case 4:		/* DWL_REQ high (download mode from the NFC service) */
		if (pn->firm) {
			p61_update_access_state(pn, P61_STATE_DWNLD, true);
			pn_gpio_set(pn->firm, 1);
			msleep(10);
		}
		return 0;
	default:
		return -EINVAL;
	}
}

static int pn553_set_spi_pwr(struct pn553_dev *pn, unsigned long arg)
{
	unsigned int cur = pn->p61_state;
	bool ext_pmu = pn->pwr_scheme == PN80T_EXT_PMU_SCHEME;

	switch (arg) {
	case 1:		/* eSE power on for an SPI session */
		if (cur & (P61_STATE_SPI | P61_STATE_SPI_PRIO))
			return -EBUSY;
		p61_update_access_state(pn, P61_STATE_SPI, true);
		/* tell the NFC service that SPI starts, unless a JCOP download is running */
		if (!(cur & P61_STATE_JCP_DWNLD))
			dwp_onoff(pn, P61_STATE_SPI);
		pn->spi_ven_enabled = true;
		if (ext_pmu)
			return 0;
		if (!pn->nfc_ven_enabled) {
			pn_gpio_set(pn->ven, 1);
			msleep(10);
		}
		pn_gpio_set(pn->ese_pwr, 1);
		usleep_range(10000, 12000);
		return 0;
	case 0:		/* SPI session ended */
		if (cur & P61_STATE_SPI_PRIO) {
			p61_update_access_state(pn, P61_STATE_SPI_PRIO, false);
			if (!(cur & P61_STATE_JCP_DWNLD)) {
				if (!(cur & P61_STATE_WIRED))
					svdd_sync_onoff(pn, P61_STATE_SPI_SVDD_SYNC_START | P61_STATE_SPI_PRIO_END);
				else
					signal_handler(pn, P61_STATE_SPI_PRIO_END);
			} else if (!(cur & P61_STATE_WIRED)) {
				svdd_sync_onoff(pn, P61_STATE_SPI_SVDD_SYNC_START);
			}
			pn->spi_ven_enabled = false;
			if (ext_pmu)
				return 0;
			if (pn->secure_timer_cnt)
				usleep_range(25000, 30000);
			if (!(cur & P61_STATE_WIRED) && !pn->secure_timer_cnt) {
				pn_gpio_set(pn->ese_pwr, 0);
				usleep_range(2500, 3000);
				svdd_sync_onoff(pn, P61_STATE_SPI_SVDD_SYNC_END);
			}
			if (!pn->nfc_ven_enabled && !pn->secure_timer_cnt) {
				pn_gpio_set(pn->ven, 0);
				msleep(10);
			}
			return 0;
		}
		if (cur & P61_STATE_SPI) {
			p61_update_access_state(pn, P61_STATE_SPI, false);
			if (!(cur & P61_STATE_WIRED) && !ext_pmu && !(cur & P61_STATE_JCP_DWNLD)) {
				svdd_sync_onoff(pn, P61_STATE_SPI_SVDD_SYNC_START | P61_STATE_SPI_END);
				if (pn->secure_timer_cnt)
					usleep_range(25000, 30000);
				if (!pn->secure_timer_cnt) {
					pn_gpio_set(pn->ese_pwr, 0);
					usleep_range(2500, 3000);
					svdd_sync_onoff(pn, P61_STATE_SPI_SVDD_SYNC_END);
				}
			} else {
				if (!(cur & P61_STATE_JCP_DWNLD)) {
					if (pn->pwr_scheme == PN80T_LEGACY_PWR_SCHEME)
						svdd_sync_onoff(pn, P61_STATE_SPI_SVDD_SYNC_START | P61_STATE_SPI_END);
					else
						signal_handler(pn, P61_STATE_SPI_END);
				} else if (pn->pwr_scheme == PN80T_LEGACY_PWR_SCHEME) {
					svdd_sync_onoff(pn, P61_STATE_SPI_SVDD_SYNC_START);
				}
				if (pn->pwr_scheme == PN80T_LEGACY_PWR_SCHEME) {
					pn_gpio_set(pn->ese_pwr, 0);
					svdd_sync_onoff(pn, P61_STATE_SPI_SVDD_SYNC_END);
				}
			}
			pn->spi_ven_enabled = false;
			if (!pn->nfc_ven_enabled && !ext_pmu && !pn->secure_timer_cnt) {
				pn_gpio_set(pn->ven, 0);
				msleep(10);
			}
			return 0;
		}
		return -EPERM;
	case 2:		/* eSE power reset */
		if (!(cur & (P61_STATE_IDLE | P61_STATE_SPI | P61_STATE_SPI_PRIO)))
			return -EBUSY;
		if (!pn->spi_ven_enabled) {
			pn->spi_ven_enabled = true;
			if (!pn->nfc_ven_enabled && !ext_pmu) {
				pn_gpio_set(pn->ven, 1);
				msleep(10);
			}
		}
		if (!ext_pmu && !pn->secure_timer_cnt) {
			svdd_sync_onoff(pn, P61_STATE_SPI_SVDD_SYNC_START);
			pn_gpio_set(pn->ese_pwr, 0);
			svdd_sync_onoff(pn, P61_STATE_SPI_SVDD_SYNC_END);
			msleep(10);
			if (!pn_gpio_get(pn->ese_pwr))
				pn_gpio_set(pn->ese_pwr, 1);
			msleep(10);
		}
		return 0;
	case 3:		/* SPI session with priority */
		if (cur & (P61_STATE_SPI | P61_STATE_SPI_PRIO))
			return -EBUSY;
		p61_update_access_state(pn, P61_STATE_SPI_PRIO, true);
		if (cur & P61_STATE_WIRED)
			dwp_onoff(pn, P61_STATE_SPI_PRIO);
		pn->spi_ven_enabled = true;
		if (!ext_pmu) {
			if (!pn->nfc_ven_enabled) {
				pn_gpio_set(pn->ven, 1);
				msleep(10);
			}
			pn_gpio_set(pn->ese_pwr, 1);
			usleep_range(10000, 12000);
		}
		return 0;
	case 4:		/* priority session becomes a normal one */
		if (!(cur & P61_STATE_SPI_PRIO))
			return -EBADRQC;
		p61_update_access_state(pn, P61_STATE_SPI_PRIO, false);
		p61_update_access_state(pn, P61_STATE_SPI, true);
		if (cur & P61_STATE_WIRED)
			signal_handler(pn, P61_STATE_SPI_PRIO_END);
		return 0;
	case 5:
		release_ese_lock(pn);
		return 0;
	case 6:		/* ISO reset requested by the SPI driver */
		if (cur & P61_STATE_WIRED)
			return -EPERM;
		if (cur & P61_STATE_SPI)
			p61_update_access_state(pn, P61_STATE_SPI, false);
		else if (cur & P61_STATE_SPI_PRIO)
			p61_update_access_state(pn, P61_STATE_SPI_PRIO, false);
		if (pn->iso_rst) {
			pn_gpio_set(pn->iso_rst, 0);
			msleep(50);
			pn_gpio_set(pn->iso_rst, 1);
			msleep(50);
		}
		return 0;
	default:
		return -EBADRQC;
	}
}

static int pn553_set_wired_access(struct pn553_dev *pn, unsigned long arg)
{
	unsigned int cur = pn->p61_state;

	switch (arg) {
	case 1:		/* DWP (NFCC) takes the eSE */
		if (!cur)
			return -EBUSY;
		p61_update_access_state(pn, P61_STATE_WIRED, true);
		if (cur & P61_STATE_SPI_PRIO)
			signal_handler(pn, P61_STATE_SPI_PRIO);
		if ((cur & (P61_STATE_SPI | P61_STATE_SPI_PRIO)) == 0 && pn->pwr_scheme == PN67T_PWR_SCHEME)
			pn_gpio_set(pn->ese_pwr, 1);
		return 0;
	case 0:		/* DWP released the eSE */
		if (!(cur & P61_STATE_WIRED))
			return -EPERM;
		p61_update_access_state(pn, P61_STATE_WIRED, false);
		if ((cur & (P61_STATE_SPI | P61_STATE_SPI_PRIO)) == 0 && pn->pwr_scheme == PN67T_PWR_SCHEME) {
			svdd_sync_onoff(pn, P61_STATE_SPI_SVDD_SYNC_START);
			pn_gpio_set(pn->ese_pwr, 0);
			svdd_sync_onoff(pn, P61_STATE_SPI_SVDD_SYNC_END);
		}
		return 0;
	case 2:		/* eSE power off (PN67T scheme) */
		if (pn->pwr_scheme == PN67T_PWR_SCHEME) {
			svdd_sync_onoff(pn, P61_STATE_SPI_SVDD_SYNC_START);
			pn_gpio_set(pn->ese_pwr, 0);
			svdd_sync_onoff(pn, P61_STATE_SPI_SVDD_SYNC_END);
		}
		return 0;
	case 3:		/* eSE power on (PN67T scheme) */
		if (pn->pwr_scheme == PN67T_PWR_SCHEME)
			pn_gpio_set(pn->ese_pwr, 1);
		return 0;
	case 4:
		release_ese_lock(pn);
		return 0;
	default:
		return -EBADRQC;
	}
}

static long pn553_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct pn553_dev *pn = filp->private_data;
	long ret = 0;

	if (_IOC_TYPE(cmd) != PN544_MAGIC)
		return -ENOTTY;

	/* requests that must not wait for the state mutex */
	switch (_IOC_NR(cmd)) {
	case PN_GET_ESE_ACCESS:
		return get_ese_lock(pn, arg);
	case PN_REL_SVDD_WAIT:
		up(&pn->svdd_sync_onoff_sema);
		return 0;
	case PN_SET_NFC_SERVICE_PID:
		return pn553_set_service_pid(pn, arg);
	case PN_REL_DWPONOFF_WAIT:
		complete(&pn->dwp_onoff_sema);
		return 0;
	default:
		break;
	}

	guard(mutex)(&pn->p61_state_mutex);
	switch (_IOC_NR(cmd)) {
	case PN_SET_PWR:
		ret = pn553_set_pwr(pn, arg);
		break;
	case PN_SET_SPI_PWR:
		ret = pn553_set_spi_pwr(pn, arg);
		break;
	case PN_GET_PWR_STATUS:
		if (put_user(pn->p61_state, (int __user *)arg))
			ret = -EFAULT;
		break;
	case PN_SET_WIRED_ACCESS:
		ret = pn553_set_wired_access(pn, arg);
		break;
	case PN_SET_POWER_SCHEME:
		if (arg == PN67T_PWR_SCHEME || arg == PN80T_LEGACY_PWR_SCHEME || arg == PN80T_EXT_PMU_SCHEME)
			pn->pwr_scheme = arg;
		break;
	case PN_SET_DWNLD_STATUS:
		ret = set_jcop_download_state(pn, arg);
		break;
	case PN_SECURE_TIMER_SESSION:
		secure_timer_operation(pn, arg);
		break;
	case PN_SET_FIRM_GPIO:
		pn_gpio_set(pn->firm, !!arg);
		break;
	default:
		ret = -EINVAL;
	}
	return ret;
}

static int pn553_open(struct inode *inode, struct file *filp)
{
	struct pn553_dev *pn = container_of(filp->private_data, struct pn553_dev, misc);

	/* one user at a time: the node carries the controller's NCI stream (card data) */
	if (atomic_cmpxchg(&pn->in_use, 0, 1))
		return -EBUSY;
	filp->private_data = pn;
	return 0;
}

static int pn553_release(struct inode *inode, struct file *filp)
{
	struct pn553_dev *pn = filp->private_data;

	atomic_set(&pn->in_use, 0);
	return 0;
}

static const struct file_operations pn553_fops = {
	.owner = THIS_MODULE,
	.read = pn553_read,
	.write = pn553_write,
	.open = pn553_open,
	.release = pn553_release,
	.flush = pn553_flush,
	.unlocked_ioctl = pn553_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

/* --------------------------------------------------------------------------------------------- */
/* probe / PM                                                                                    */
/* --------------------------------------------------------------------------------------------- */

/* The device tree uses legacy "nxp,pn544-*" gpio properties, so the descriptor is looked up by OF gpio number. */
static int pn553_gpio(struct device *dev, const char *prop, unsigned long flags, const char *label,
		      bool required, struct gpio_desc **out)
{
	int gpio = of_get_named_gpio(dev->of_node, prop, 0);
	int ret;

	*out = NULL;
	if (gpio < 0)
		return required ? dev_err_probe(dev, gpio, "missing %s\n", prop) : 0;
	ret = devm_gpio_request_one(dev, gpio, flags, label);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request gpio %d (%s)\n", gpio, prop);
	*out = gpio_to_desc(gpio);
	return 0;
}

static void pn553_release_service_pid(void *data)
{
	struct pn553_dev *pn = data;

	put_pid(pn->nfc_service_pid);
	pn->nfc_service_pid = NULL;
}

static int pn553_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct pn553_dev *pn;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return dev_err_probe(dev, -ENODEV, "adapter lacks I2C_FUNC_I2C\n");

	pn = devm_kzalloc(dev, sizeof(*pn), GFP_KERNEL);
	if (!pn)
		return -ENOMEM;

	ret = pn553_gpio(dev, "nxp,pn544-irq", GPIOF_IN, "nfc_irq_gpio", true, &pn->irq_gpio) ?:
	      pn553_gpio(dev, "nxp,pn544-ven", GPIOF_OUT_INIT_LOW, "nfc_reset_gpio", true, &pn->ven) ?:
	      pn553_gpio(dev, "nxp,pn544-fw-dwnld", GPIOF_OUT_INIT_LOW, "nfc_firm_gpio", true, &pn->firm) ?:
	      pn553_gpio(dev, "nxp,pn544-ese-pwr", GPIOF_OUT_INIT_LOW, "nfc_ese_pwr", false, &pn->ese_pwr) ?:
	      pn553_gpio(dev, "nxp,pn544-iso-pwr-rst", GPIOF_OUT_INIT_HIGH, "nfc_iso_rst", false, &pn->iso_rst);
	if (ret)
		return ret;

	pn->client = client;
	pn->p61_state = P61_STATE_IDLE;
	pn->pwr_scheme = PN80T_LEGACY_PWR_SCHEME;
	init_waitqueue_head(&pn->read_wq);
	ret = devm_mutex_init(dev, &pn->read_mutex) ?: devm_mutex_init(dev, &pn->p61_state_mutex);
	if (ret)
		return ret;
	spin_lock_init(&pn->irq_enabled_lock);
	atomic_set(&pn->in_use, 0);
	spin_lock_init(&pn->pid_lock);
	ret = devm_add_action_or_reset(dev, pn553_release_service_pid, pn);
	if (ret)
		return ret;
	sema_init(&pn->ese_access_sema, 1);
	sema_init(&pn->svdd_sync_onoff_sema, 0);
	init_completion(&pn->dwp_onoff_sema);
	INIT_WORK(&pn->secure_timer_work, secure_timer_work_fn);
	timer_setup(&pn->secure_timer, secure_timer_cb, 0);

	ret = gpiod_to_irq(pn->irq_gpio);
	if (ret < 0)
		return dev_err_probe(dev, ret, "irq gpio has no interrupt\n");
	client->irq = ret;

	pn->secure_timer_wq = alloc_ordered_workqueue("pn553_sectimer", 0);
	if (!pn->secure_timer_wq)
		return -ENOMEM;

	i2c_set_clientdata(client, pn);
	/* level triggered line: keep it masked until a reader asks for data, no window after request_irq() */
	pn->irq_enabled = false;
	ret = request_irq(client->irq, pn553_irq_handler, IRQF_TRIGGER_HIGH | IRQF_NO_AUTOEN, client->name, pn);
	if (ret) {
		dev_err(dev, "cannot request irq %d\n", client->irq);
		goto err_wq;
	}

	device_init_wakeup(dev, true);
	irq_set_irq_wake(client->irq, 1);

	pn->misc.minor = MISC_DYNAMIC_MINOR;
	pn->misc.name = "pn553";
	pn->misc.fops = &pn553_fops;
	pn->misc.parent = dev;
	ret = misc_register(&pn->misc);
	if (ret) {
		dev_err(dev, "cannot register pn553\n");
		goto err_irq;
	}
	dev_info(dev, "NFC controller on irq %d (ven=%d dwl=%d ese_pwr=%d)\n", client->irq, desc_to_gpio(pn->ven),
		 desc_to_gpio(pn->firm), pn->ese_pwr ? desc_to_gpio(pn->ese_pwr) : -1);
	return 0;

err_irq:
	device_init_wakeup(dev, false);
	free_irq(client->irq, pn);
err_wq:
	destroy_workqueue(pn->secure_timer_wq);
	return ret;
}

static void pn553_remove(struct i2c_client *client)
{
	struct pn553_dev *pn = i2c_get_clientdata(client);

	misc_deregister(&pn->misc);
	timer_shutdown_sync(&pn->secure_timer);
	cancel_work_sync(&pn->secure_timer_work);
	free_irq(client->irq, pn);
	device_init_wakeup(&client->dev, false);
	destroy_workqueue(pn->secure_timer_wq);
	pn_gpio_set(pn->ven, 0);
	pn_gpio_set(pn->firm, 0);
}

static int pn553_suspend(struct device *dev)
{
	struct pn553_dev *pn = dev_get_drvdata(dev);

	/* data pending from the controller: do not sleep through it */
	if (pn->nfc_ven_enabled && pn_gpio_get(pn->irq_gpio)) {
		pm_wakeup_dev_event(dev, 5000, false);
		return -EBUSY;
	}
	pn553_enable_irq(pn);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(pn553_pm_ops, pn553_suspend, NULL);

static const struct of_device_id pn553_of_match[] = {
	{ .compatible = "nxp,pn544" },
	{ .compatible = "mediatek,nfc" },
	{}
};
MODULE_DEVICE_TABLE(of, pn553_of_match);

static const struct i2c_device_id pn553_id[] = {
	{ "pn544" },
	{}
};
MODULE_DEVICE_TABLE(i2c, pn553_id);

static struct i2c_driver pn553_driver = {
	.id_table = pn553_id,
	.probe = pn553_probe,
	.remove = pn553_remove,
	.driver = {
		.name = "pn553",
		.of_match_table = pn553_of_match,
		.pm = pm_sleep_ptr(&pn553_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};

module_i2c_driver(pn553_driver);

MODULE_DESCRIPTION("SLM / NXP pn8xT compatible NFC controller driver");
MODULE_AUTHOR("NXP Semiconductors");
MODULE_LICENSE("GPL");
