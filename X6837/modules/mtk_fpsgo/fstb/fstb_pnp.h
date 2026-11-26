/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Transsion "pnp" accessors for the fstb tunables, used by pnpmgr.
 * Included at the end of fstb.c because it works on its static state.
 */

int g_tran_pnp_fix_fps;
EXPORT_SYMBOL(g_tran_pnp_fix_fps);
char g_tran_pnp_fix_fps_comm[16];
EXPORT_SYMBOL(g_tran_pnp_fix_fps_comm);

int pnp_fstb_get_fix_fps(char *buf)
{
	return sprintf(buf, "%d\n", g_tran_pnp_fix_fps);
}
EXPORT_SYMBOL(pnp_fstb_get_fix_fps);

int pnp_fstb_set_fix_fps(char *buf, int count)
{
	int val = 0;

	sscanf(buf, "%d", &val);
	mutex_lock(&fstb_lock);
	/* 0 disables the override, otherwise 10..240 fps */
	if (val == 0 || (unsigned int)(val - 10) < 0xe7) {
		g_tran_pnp_fix_fps = val;
		mutex_unlock(&fstb_lock);
		return count;
	}
	mutex_unlock(&fstb_lock);
	return -EINVAL;
}
EXPORT_SYMBOL(pnp_fstb_set_fix_fps);

int pnp_fstb_get_fix_fps_comm(char *buf)
{
	char comm[17] = {};

	memcpy(comm, g_tran_pnp_fix_fps_comm, sizeof(g_tran_pnp_fix_fps_comm));
	return sprintf(buf, "%s\n", comm);
}
EXPORT_SYMBOL(pnp_fstb_get_fix_fps_comm);

int pnp_fstb_set_fix_fps_comm(char *buf, int count)
{
	char comm[17] = {};

	sscanf(buf, "%16s", comm);
	mutex_lock(&fstb_lock);
	memcpy(g_tran_pnp_fix_fps_comm, comm, sizeof(g_tran_pnp_fix_fps_comm));
	mutex_unlock(&fstb_lock);
	return count;
}
EXPORT_SYMBOL(pnp_fstb_set_fix_fps_comm);

int pnp_fstb_get_margin_mode(char *buf)
{
	return sprintf(buf, "%d\n", margin_mode);
}
EXPORT_SYMBOL(pnp_fstb_get_margin_mode);

int pnp_fstb_set_margin_mode(char *buf, int count)
{
	int val = 0;

	sscanf(buf, "%d", &val);
	if (val >= 3)
		return -EINVAL;
	mutex_lock(&fstb_lock);
	if (margin_mode != val)
		margin_mode = val;
	mutex_unlock(&fstb_lock);
	return count;
}
EXPORT_SYMBOL(pnp_fstb_set_margin_mode);

int pnp_fstb_get_margin_mode_dbnc_a(char *buf)
{
	return sprintf(buf, "%d\n", margin_mode_dbnc_a);
}
EXPORT_SYMBOL(pnp_fstb_get_margin_mode_dbnc_a);

int pnp_fstb_set_margin_mode_dbnc_a(char *buf, int count)
{
	int val = 0;

	sscanf(buf, "%d", &val);
	if (val < 1)
		return -EINVAL;
	mutex_lock(&fstb_lock);
	if (margin_mode_dbnc_a != val)
		margin_mode_dbnc_a = val;
	mutex_unlock(&fstb_lock);
	return count;
}
EXPORT_SYMBOL(pnp_fstb_set_margin_mode_dbnc_a);

int pnp_fstb_get_margin_mode_dbnc_b(char *buf)
{
	return sprintf(buf, "%d\n", margin_mode_dbnc_b);
}
EXPORT_SYMBOL(pnp_fstb_get_margin_mode_dbnc_b);

int pnp_fstb_set_margin_mode_dbnc_b(char *buf, int count)
{
	int val = 0;

	sscanf(buf, "%d", &val);
	if (val < 1)
		return -EINVAL;
	mutex_lock(&fstb_lock);
	if (margin_mode_dbnc_b != val)
		margin_mode_dbnc_b = val;
	mutex_unlock(&fstb_lock);
	return count;
}
EXPORT_SYMBOL(pnp_fstb_set_margin_mode_dbnc_b);

int pnp_fstb_get_self_ctrl_fps_enable(char *buf)
{
	return sprintf(buf, "%d", fstb_self_ctrl_fps_enable);
}
EXPORT_SYMBOL(pnp_fstb_get_self_ctrl_fps_enable);

int pnp_fstb_set_self_ctrl_fps_enable(char *buf, int count)
{
	int val = 0;

	sscanf(buf, "%d", &val);
	if (val >= 2)
		return -EINVAL;
	mutex_lock(&fstb_lock);
	fstb_self_ctrl_fps_enable = val != 0;
	mutex_unlock(&fstb_lock);
	return count;
}
EXPORT_SYMBOL(pnp_fstb_set_self_ctrl_fps_enable);

int pnp_fstb_get_tune_error_threshold(char *buf)
{
	return sprintf(buf, "%d\n", fps_error_threshold);
}
EXPORT_SYMBOL(pnp_fstb_get_tune_error_threshold);

int pnp_fstb_set_tune_error_threshold(char *buf, int count)
{
	int val = 0;

	sscanf(buf, "%d", &val);
	mutex_lock(&fstb_lock);
	if (val >= 101) {
		mutex_unlock(&fstb_lock);
		return -EINVAL;
	}
	fps_error_threshold = val;
	mutex_unlock(&fstb_lock);
	return count;
}
EXPORT_SYMBOL(pnp_fstb_set_tune_error_threshold);

int pnp_fstb_get_tune_quantile(char *buf)
{
	return sprintf(buf, "%d\n", QUANTILE);
}
EXPORT_SYMBOL(pnp_fstb_get_tune_quantile);

int pnp_fstb_set_tune_quantile(char *buf, int count)
{
	int val = 0;

	sscanf(buf, "%d", &val);
	mutex_lock(&fstb_lock);
	if (val >= 101) {
		mutex_unlock(&fstb_lock);
		return -EINVAL;
	}
	QUANTILE = val;
	mutex_unlock(&fstb_lock);
	return count;
}
EXPORT_SYMBOL(pnp_fstb_set_tune_quantile);

/* "<name|pid> <n> <start>-<end> ..." per-render fps range */
int pnp_fstb_set_fps_list(char *buf, int count)
{
	struct fps_level level[10] = {};
	char name[16] = {};
	char *dup, *cur, *tok;
	int pid = 0, nr = 0, i, ret = -EINVAL;
	bool is_pid;

	if (count > 0x100)
		return -ENOMEM;
	dup = kmalloc(count + 1, GFP_KERNEL);
	if (!dup)
		return -ENOMEM;
	strncpy(dup, buf, count);
	dup[count] = '\0';
	cur = dup;

	tok = strsep(&cur, " ");
	if (!tok)
		goto out;
	strncpy(name, tok, sizeof(name) - 1);
	is_pid = !kstrtoint(name, 10, &pid);

	tok = strsep(&cur, " ");
	if (!tok || kstrtoint(tok, 10, &nr) || nr > 10)
		goto out;

	for (i = 0; i < nr; i++) {
		tok = strsep(&cur, " ");
		if (!tok || sscanf(tok, "%d-%d", &level[i].start, &level[i].end) != 2)
			goto out;
	}

	if (!switch_redner_fps_range(is_pid ? NULL : name, is_pid ? pid : 0, nr, level))
		ret = count;
out:
	kfree(dup);
	return ret;
}
EXPORT_SYMBOL(pnp_fstb_set_fps_list);

int pnp_fstb_get_fps_list(char *buf)
{
	strcpy(buf, "default 0\n");
	return 10;
}
EXPORT_SYMBOL(pnp_fstb_get_fps_list);

/* "1 <start>-<end>" global soft fps level */
int pnp_fstb_set_soft_level(char *buf, int count)
{
	struct fps_level *lv;
	char *dup, *cur, *tok;
	int n, i, ret = -EINVAL;

	if (count > 0x100)
		return -ENOMEM;
	dup = kmalloc(count + 1, GFP_KERNEL);
	lv = kcalloc(1, sizeof(*lv), GFP_KERNEL);
	if (!dup || !lv) {
		kfree(dup);
		kfree(lv);
		return -ENOMEM;
	}
	strncpy(dup, buf, count);
	dup[count] = '\0';
	cur = dup;

	tok = strsep(&cur, " ");
	if (!tok || kstrtoint(tok, 10, &n) || n >= 2)
		goto out;

	for (i = 0; i < n; i++) {
		int a, b;

		tok = strsep(&cur, " ");
		if (!tok)
			goto out;
		if (strchr(tok, '-')) {
			if (sscanf(tok, "%d-%d", &a, &b) != 2)
				goto out;
		} else {
			if (kstrtoint(tok, 10, &a))
				goto out;
			b = a;
		}
		lv[i].start = a;
		lv[i].end = b;
	}

	mutex_lock(&fstb_lock);
	if (n == 1 && lv[0].end > 0 && lv[0].end <= lv[0].start && lv[0].start > 0) {
		fps_levels[0] = lv[0];
		max_fps_limit = min(lv[0].start, dfps_ceiling);
		min_fps_limit = min(lv[0].end, dfps_ceiling);
		ret = count;
	}
	mutex_unlock(&fstb_lock);
out:
	kfree(lv);
	kfree(dup);
	return ret;
}
EXPORT_SYMBOL(pnp_fstb_set_soft_level);

int pnp_fstb_get_soft_level(char *buf)
{
	char out[0x80] = {};
	char tmp[0x20];
	int len;

	mutex_lock(&fstb_lock);
	len = sprintf(tmp, "%d", 1);
	strncat(out, tmp, len);
	sprintf(tmp, " %d-%d", fps_levels[0].start, fps_levels[0].end);
	if (strlen(tmp) + len < sizeof(out))
		strncat(out, tmp, strlen(tmp));
	else
		printk(KERN_ERR "[pnpmgr] fpsgo boost: get fstb_soft_level out of space\n");
	mutex_unlock(&fstb_lock);

	strcpy(buf, out);
	return strlen(out);
}
EXPORT_SYMBOL(pnp_fstb_get_soft_level);
