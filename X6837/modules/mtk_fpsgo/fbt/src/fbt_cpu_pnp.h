/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Transsion "pnp" accessors for the fbt_cpu tunables, used by pnpmgr.
 * Included at the end of fbt_cpu.c because it works on its static state.
 * Setters take the textual value, return the consumed length on success and
 * -EINVAL for an out of range value; getters print the value and return the
 * number of characters written.
 */

#define PNP_FBT_GET(name, var, fmt)					\
int pnp_fbt_cpu_get_##name(char *buf)					\
{									\
	int val;							\
									\
	mutex_lock(&fbt_mlock);						\
	val = var;							\
	mutex_unlock(&fbt_mlock);					\
	return sprintf(buf, fmt, val);					\
}									\
EXPORT_SYMBOL(pnp_fbt_cpu_get_##name)

/* value must be < limit */
#define PNP_FBT_SET_LT(name, var, limit)				\
int pnp_fbt_cpu_set_##name(char *buf, int count)			\
{									\
	int val = 0;							\
									\
	sscanf(buf, "%d", &val);					\
	if (val >= (limit))						\
		return -EINVAL;						\
	mutex_lock(&fbt_mlock);						\
	var = val;							\
	mutex_unlock(&fbt_mlock);					\
	return count;							\
}									\
EXPORT_SYMBOL(pnp_fbt_cpu_set_##name)

/* value must be >= 0 */
#define PNP_FBT_SET_GE0(name, var)					\
int pnp_fbt_cpu_set_##name(char *buf, int count)			\
{									\
	int val = 0;							\
									\
	sscanf(buf, "%d", &val);					\
	if (val < 0)							\
		return -EINVAL;						\
	mutex_lock(&fbt_mlock);						\
	var = val;							\
	mutex_unlock(&fbt_mlock);					\
	return count;							\
}									\
EXPORT_SYMBOL(pnp_fbt_cpu_set_##name)

PNP_FBT_GET(aa_retarget, aa_retarget, "%d");
PNP_FBT_SET_LT(aa_retarget, aa_retarget, 2);
PNP_FBT_GET(adjust_loading, adjust_loading, "%d");
PNP_FBT_SET_LT(adjust_loading, adjust_loading, 2);
PNP_FBT_GET(bhr, bhr, "%d");
PNP_FBT_SET_LT(bhr, bhr, 101);
PNP_FBT_GET(bhr_opp, bhr_opp, "%d");
PNP_FBT_SET_GE0(bhr_opp, bhr_opp);
PNP_FBT_GET(boost_affinity, boost_affinity, "%d");
PNP_FBT_SET_LT(boost_affinity, boost_affinity, 2);
PNP_FBT_GET(boost_ta, boost_ta, "%d\n");
PNP_FBT_GET(deqtime_bound, deqtime_bound, "%d\n");
PNP_FBT_SET_GE0(deqtime_bound, deqtime_bound);
PNP_FBT_GET(floor_bound, floor_bound, "%d");
PNP_FBT_SET_LT(floor_bound, floor_bound, 21);
PNP_FBT_GET(floor_kmin, kmin, "%d");
PNP_FBT_SET_LT(floor_kmin, kmin, 21);
PNP_FBT_GET(floor_opp, floor_opp, "%d");
PNP_FBT_SET_GE0(floor_opp, floor_opp);
PNP_FBT_GET(gcc_enable, gcc_enable, "%d");
PNP_FBT_SET_LT(gcc_enable, gcc_enable, 2);
PNP_FBT_GET(llf_policy, loading_policy, "%d\n");
PNP_FBT_SET_LT(llf_policy, loading_policy, 101);
PNP_FBT_GET(loading_th, loading_th, "%d");
PNP_FBT_SET_LT(loading_th, loading_th, 101);
PNP_FBT_GET(min_rescue_percent, min_rescue_percent, "%d");
PNP_FBT_SET_LT(min_rescue_percent, min_rescue_percent, 101);
PNP_FBT_GET(qr_enable, qr_enable, "%d");
PNP_FBT_SET_LT(qr_enable, qr_enable, 2);
PNP_FBT_GET(rescue_enhance_f, rescue_enhance_f, "%d\n");
PNP_FBT_SET_LT(rescue_enhance_f, rescue_enhance_f, 101);
PNP_FBT_GET(rescue_opp_c, rescue_opp_c, "%d");
PNP_FBT_SET_GE0(rescue_opp_c, rescue_opp_c);
PNP_FBT_GET(rescue_opp_f, rescue_opp_f, "%d");
PNP_FBT_SET_GE0(rescue_opp_f, rescue_opp_f);
PNP_FBT_GET(rescue_percent, rescue_percent, "%d");
PNP_FBT_SET_LT(rescue_percent, rescue_percent, 101);
PNP_FBT_GET(rescue_second_enable, rescue_second_enable, "%d");
PNP_FBT_SET_LT(rescue_second_enable, rescue_second_enable, 2);
PNP_FBT_GET(rescue_second_g_enable, rescue_second_g_enable, "%d");
PNP_FBT_SET_LT(rescue_second_g_enable, rescue_second_g_enable, 2);
PNP_FBT_GET(run_time_percent, run_time_percent, "%d");
PNP_FBT_SET_LT(run_time_percent, run_time_percent, 101);
PNP_FBT_GET(short_min_rescue_p, short_min_rescue_p, "%d");
PNP_FBT_SET_LT(short_min_rescue_p, short_min_rescue_p, 101);
PNP_FBT_GET(short_rescue_ns, short_rescue_ns, "%d");
PNP_FBT_GET(ultra_rescue, ultra_rescue, "%d\n");
PNP_FBT_GET(variance, variance, "%d");
PNP_FBT_SET_LT(variance, variance, 101);

int pnp_fbt_cpu_set_short_rescue_ns(char *buf, int count)
{
	int val = 0;

	sscanf(buf, "%d", &val);
	short_rescue_ns = val;
	return count;
}
EXPORT_SYMBOL(pnp_fbt_cpu_set_short_rescue_ns);

/* only bit 0 of enable_ceiling is controlled from here */
int pnp_fbt_cpu_get_enable_ceiling(char *buf)
{
	int val;

	mutex_lock(&fbt_mlock);
	val = enable_ceiling;
	mutex_unlock(&fbt_mlock);
	return sprintf(buf, "%d", val);
}
EXPORT_SYMBOL(pnp_fbt_cpu_get_enable_ceiling);

int pnp_fbt_cpu_set_enable_ceiling(char *buf, int count)
{
	int val = 0;

	sscanf(buf, "%d", &val);
	if (val >= 2)
		return -EINVAL;
	mutex_lock(&fbt_mlock);
	enable_ceiling = (enable_ceiling & ~1U) | (val != 0);
	mutex_unlock(&fbt_mlock);
	return count;
}
EXPORT_SYMBOL(pnp_fbt_cpu_set_enable_ceiling);

int pnp_fbt_cpu_set_boost_ta(char *buf, int count)
{
	int val = 0;

	sscanf(buf, "%d", &val);
	if (val >= 2)
		return -EINVAL;

	mutex_lock(&fbt_mlock);
	if (!val && boost_ta)
		fbt_clear_boost_value();
	boost_ta = val;
	mutex_unlock(&fbt_mlock);

	if (val) {
		fpsgo_clear_uclamp_boost();
		cm_mgr_perf_set_status(0);
		fpsgo_systrace_c_fstb(-100, 0, 0, "notify_cm");
	}
	return count;
}
EXPORT_SYMBOL(pnp_fbt_cpu_set_boost_ta);

int pnp_fbt_cpu_set_ultra_rescue(char *buf, int count)
{
	int val = 0;

	sscanf(buf, "%d", &val);
	if (val >= 2)
		return -EINVAL;

	mutex_lock(&fbt_mlock);
	if (!fbt_enable) {
		mutex_unlock(&fbt_mlock);
		return 0;
	}
	fbt_set_ultra_rescue_locked(val);
	mutex_unlock(&fbt_mlock);
	return count;
}
EXPORT_SYMBOL(pnp_fbt_cpu_set_ultra_rescue);

/* target time offset / enable (applied by the FRE target-time logic) */
int g_tran_pnp_tgt_t_en;
int g_tran_pnp_tgt_t_offset_a;
int g_tran_pnp_tgt_t_offset_b;
EXPORT_SYMBOL(g_tran_pnp_tgt_t_en);
EXPORT_SYMBOL(g_tran_pnp_tgt_t_offset_a);
EXPORT_SYMBOL(g_tran_pnp_tgt_t_offset_b);

#define TGT_TIME_OFFSET_MAX 0x895440

int pnp_fbt_cpu_get_tgt_time_en(char *buf)
{
	return sprintf(buf, "%d\n", g_tran_pnp_tgt_t_en);
}
EXPORT_SYMBOL(pnp_fbt_cpu_get_tgt_time_en);

int pnp_fbt_cpu_set_tgt_time_en(char *buf, int count)
{
	int val = 0;

	sscanf(buf, "%d", &val);
	if (val >= 2)
		return -EINVAL;
	g_tran_pnp_tgt_t_en = val;
	return count;
}
EXPORT_SYMBOL(pnp_fbt_cpu_set_tgt_time_en);

int pnp_fbt_cpu_get_tgt_time_offset_a(char *buf)
{
	return sprintf(buf, "%d\n", g_tran_pnp_tgt_t_offset_a);
}
EXPORT_SYMBOL(pnp_fbt_cpu_get_tgt_time_offset_a);

int pnp_fbt_cpu_set_tgt_time_offset_a(char *buf, int count)
{
	int val = 0;

	sscanf(buf, "%d", &val);
	if (val > TGT_TIME_OFFSET_MAX)
		return -EINVAL;
	g_tran_pnp_tgt_t_offset_a = val;
	return count;
}
EXPORT_SYMBOL(pnp_fbt_cpu_set_tgt_time_offset_a);

int pnp_fbt_cpu_get_tgt_time_offset_b(char *buf)
{
	return sprintf(buf, "%d\n", g_tran_pnp_tgt_t_offset_b);
}
EXPORT_SYMBOL(pnp_fbt_cpu_get_tgt_time_offset_b);

int pnp_fbt_cpu_set_tgt_time_offset_b(char *buf, int count)
{
	int val = 0;

	sscanf(buf, "%d", &val);
	if (val > TGT_TIME_OFFSET_MAX)
		return -EINVAL;
	g_tran_pnp_tgt_t_offset_b = val;
	return count;
}
EXPORT_SYMBOL(pnp_fbt_cpu_set_tgt_time_offset_b);

/* boost mode string ("gm:" systrace tag) */
static char g_tran_pnp_boost_mode[128];

int pnp_fbt_cpu_set_boost_mode(char *buf, int count)
{
	size_t len = strlen(buf);

	if (strcmp(g_tran_pnp_boost_mode, buf) && len >= 3 && len < 128) {
		fpsgo_systrace_c_fstb(-100, 0, 0, "gm:%s", g_tran_pnp_boost_mode);
		strcpy(g_tran_pnp_boost_mode, buf);
		fpsgo_systrace_c_fstb(-100, 0, 1, "gm:%s", buf);
	}
	return count;
}
EXPORT_SYMBOL(pnp_fbt_cpu_set_boost_mode);

/* forecast rescue (FRE) enable and application list */
#define FRE_RESCUE_LIST_MAX 10

struct fre_rescue_item {
	char name[16];		/* process name */
	char thread[16];	/* thread name */
	u32 used;
	u32 flag;
	u32 mask;
	u32 pad;
	u64 data[3];
};

struct fre_rescue_item g_tran_pnp_forecast_resuce_list[FRE_RESCUE_LIST_MAX];
/* snapshot of the list taken when forecast rescue is switched on */
struct fre_rescue_item g_tran_minitop_forecast_resuce_ref_list[FRE_RESCUE_LIST_MAX];
EXPORT_SYMBOL(g_tran_pnp_forecast_resuce_list);
EXPORT_SYMBOL(g_tran_minitop_forecast_resuce_ref_list);

int pnp_fbt_cpu_get_forecast_resuce_en(char *buf)
{
	unsigned long flags;
	int val;

	fbt_potential_lock_raw(&flags);
	val = g_tran_pnp_forecast_resuce_en;
	fbt_potential_unlock_raw(flags);
	return sprintf(buf, "%d\n", val);
}
EXPORT_SYMBOL(pnp_fbt_cpu_get_forecast_resuce_en);

int pnp_fbt_cpu_set_forecast_resuce_en(char *buf, int count)
{
	unsigned long flags;
	int val = 0;
	int i;

	sscanf(buf, "%d", &val);
	if (val >= 2)
		return -EINVAL;
	if (!g_fre_init_ready)
		return count;

	mutex_lock(&fbt_mlock);
	fbt_potential_lock_raw(&flags);
	if (val != g_tran_pnp_forecast_resuce_en) {
		if (!val) {
			g_tran_pnp_forecast_resuce_en = 0;
			smp_mb();
			for (i = 0; i < FRE_RESCUE_LIST_MAX; i++) {
				struct fre_rescue_item *it = &g_tran_pnp_forecast_resuce_list[i];
				struct fre_rescue_item *ref = &g_tran_minitop_forecast_resuce_ref_list[i];

				it->used = 0;
				ref->used = 0;
				it->data[0] = it->data[1] = 0;
				ref->data[0] = ref->data[1] = 0;
			}
		} else {
			for (i = 0; i < FRE_RESCUE_LIST_MAX; i++) {
				struct fre_rescue_item *it = &g_tran_pnp_forecast_resuce_list[i];
				struct fre_rescue_item *ref = &g_tran_minitop_forecast_resuce_ref_list[i];

				if (!it->used)
					break;
				memcpy(ref->name, it->name, sizeof(ref->name));
				memcpy(ref->thread, it->thread, sizeof(ref->thread));
				ref->used = 1;
				ref->flag = it->flag;
				ref->mask = it->mask;
			}
			smp_mb();
			g_tran_pnp_forecast_resuce_en = val;
		}
	}
	fbt_potential_unlock_raw(flags);
	mutex_unlock(&fbt_mlock);
	return count;
}
EXPORT_SYMBOL(pnp_fbt_cpu_set_forecast_resuce_en);

/* "<process>,<thread>,<flag>,<count>" */
int pnp_fbt_cpu_set_forecast_resuce_list(char *buf, int count)
{
	char *dup, *cur, *proc, *thr, *tmp;
	u32 flag, nr;
	int i, ret = -EINVAL;
	unsigned long flags;
	int en;

	if (!g_fre_init_ready)
		return count;
	fbt_potential_lock_raw(&flags);
	en = g_tran_pnp_forecast_resuce_en;
	fbt_potential_unlock_raw(flags);
	if (en)
		return count;
	if (count > 0x100)
		return -ENOMEM;

	dup = kzalloc(0x200, GFP_KERNEL);
	if (!dup)
		return -ENOMEM;
	strncpy(dup, buf, count);
	dup[count] = '\0';
	cur = dup;

	proc = strsep(&cur, ",");
	if (!proc || !strncmp(proc, "null", 5) || strlen(proc) < 4)
		goto out;
	thr = strsep(&cur, ",");
	if (!thr || !strncmp(thr, "null", 5) || strlen(thr) < 4)
		goto out;
	tmp = strsep(&cur, ",");
	if (!tmp || kstrtouint(tmp, 10, &flag) || !(flag & 0xf) || !cur)
		goto out;
	if (kstrtouint(cur, 10, &nr) || nr > 10)
		goto out;

	ret = -ENOSPC;
	mutex_lock(&fbt_mlock);
	for (i = 0; i < FRE_RESCUE_LIST_MAX; i++) {
		struct fre_rescue_item *it = &g_tran_pnp_forecast_resuce_list[i];

		if (!it->used) {
			it->used = 1;
			memset(it->name, 0, sizeof(it->name));
			memset(it->thread, 0, sizeof(it->thread));
			memcpy(it->name, proc, min_t(size_t, strlen(proc), 15));
			memcpy(it->thread, thr, min_t(size_t, strlen(thr), 15));
			it->flag = flag;
			it->mask = nr ? 1U << ((nr - 1) & 0x1f) : 0;
			ret = count;
			break;
		}
		if (!strcmp(it->name, proc) && !strcmp(it->thread, thr)) {
			ret = count;
			break;
		}
	}
	mutex_unlock(&fbt_mlock);
out:
	kfree(dup);
	return ret;
}
EXPORT_SYMBOL(pnp_fbt_cpu_set_forecast_resuce_list);

int pnp_fbt_cpu_get_forecast_resuce_list(char *buf)
{
	char *out, line[128];
	unsigned long flags;
	int i, len = 0;

	out = kzalloc(0x200, GFP_KERNEL);
	if (!out)
		return -ENOMEM;

	mutex_lock(&fbt_mlock);
	for (i = 0; i < FRE_RESCUE_LIST_MAX; i++) {
		struct fre_rescue_item *it = &g_tran_pnp_forecast_resuce_list[i];
		struct fre_rescue_item *ref = &g_tran_minitop_forecast_resuce_ref_list[i];

		if (!it->used) {
			mutex_unlock(&fbt_mlock);
			if (!i)
				strcpy(line, "null,null\n");
			else
				strcpy(line, "\n");
			goto done;
		}

		fbt_potential_lock_raw(&flags);
		it->flag = ref->flag;
		it->mask = ref->mask;
		it->used = ref->used;
		it->data[0] = ref->data[0];
		it->data[1] = ref->data[1];
		fbt_potential_unlock_raw(flags);

		memset(line, 0, sizeof(line));
		if (strlen(it->name) && strlen(it->thread))
			sprintf(line, "%s,%s,%x,%x,%x,%x\n", it->name, it->thread,
				it->flag, it->mask, (u32)it->data[0], (u32)it->data[1]);
		len += strlen(line);
		if (len < 0x1fe)
			strncat(out, line, len);
	}
	mutex_unlock(&fbt_mlock);
	strcpy(line, "\n");
done:
	strncat(out, line, strlen(line));
	strcpy(buf, out);
	len = strlen(out);
	kfree(out);
	return len;
}
EXPORT_SYMBOL(pnp_fbt_cpu_get_forecast_resuce_list);

/* ---- FRE hooks living in fbt_cpu.c (they use fbt state) ---- */

void fbt_potential_add_freq_ceiling(struct render_info *thr)
{
	int enhance_f = rescue_enhance_f;
	int second_enhance_f = rescue_second_enhance_f;
	struct cpu_ctrl_data *pld;
	unsigned int opp_c;
	int i;

	if (g_fre_thm_max_pid == thr->tgid && g_fre_thm_enable > 0) {
		int ctl = min(g_fre_thm_ctl, 5);

		if (ctl > 2) {
			second_enhance_f = ((105 - ctl * 5) * rescue_second_enhance_f) / 100;
			enhance_f = ((103 - ctl * 5) * rescue_enhance_f) / 100;
			fpsgo_systrace_c_fstb(thr->tgid, 0, enhance_f, "enhance_f");
			fpsgo_systrace_c_fstb(thr->tgid, 0, second_enhance_f, "s_enhance_f");
		}
	}

	pld = kcalloc(cluster_num, sizeof(struct cpu_ctrl_data), GFP_KERNEL);
	if (!pld)
		return;

	opp_c = rescue_opp_c;
	if (thr->boost_info.cur_stage > 1) {
		opp_c = NR_FREQ_CPU - 1;
		enhance_f = second_enhance_f;
		if (!rescue_second_copp)
			opp_c = 0;
	}

	fbt_get_new_base_blc(pld, thr->boost_info.last_blc, enhance_f, opp_c);

	if (limit_clus_ceil) {
		for (i = 0; i < cluster_num; i++) {
			unsigned int opp = limit_clus_ceil[i].ropp;

			if (opp - 1 < NR_FREQ_CPU - 1)
				pld[i].max = min_t(unsigned int, cpu_dvfs[i].power[opp], pld[i].max);
		}
	}

	fbt_set_ceiling(pld, thr->pid, thr->buffer_id);
	fpsgo_systrace_c_fstb(-100, 0, 0, "fre free bhr");
	kfree(pld);
}
EXPORT_SYMBOL(fbt_potential_add_freq_ceiling);
