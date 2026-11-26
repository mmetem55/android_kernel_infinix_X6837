// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2021 MediaTek Inc.
 *
 * XGF EMA2 runtime predictor (fixed point, 8 tap adaptive FIR with
 * periodic Levinson-Durbin re-estimation of the AR coefficients).
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include "xgf.h"

#define EMA2_ORDER 8

/* x * 2^cs */
static inline long long ema2_up(long long x, int cs)
{
	return cs >= 0 ? x * (1LL << cs) : x / (1LL << -cs);
}

/* round-half-away-from-zero (x / 2^cs) */
static inline long long ema2_down(long long x, int cs)
{
	long long d;

	if (cs <= 0)
		return x * (1LL << -cs);
	d = 1LL << cs;
	return (x >= 0 ? (x + (d >> 1)) : (x - (d >> 1))) / d;
}

static inline int ema2_idx(int base, int off)
{
	return (base + off) & (EMA2_ORDER - 1);
}

static void ema2_gradient_update(struct xgf_ema2_predictor *pt, long long x)
{
	int cs = pt->coeff_shift;
	long long denom;
	int i;

	for (i = 0; i < EMA2_ORDER; i++) {
		long long xr = pt->x_record[ema2_idx(pt->record_idx, -1 - i)];
		long long t1 = ema2_down(pt->L[i] * pt->alpha * pt->W[i], cs);
		long long t2 = ((pt->one - pt->alpha) * (pt->xt_last - x) -
				pt->mu) * xr;

		pt->nabla[i] = ema2_down(t1 + t2, cs);
	}

	for (i = 0; i < EMA2_ORDER; i++) {
		long long a = pt->nabla[i] < 0 ? -pt->nabla[i] : pt->nabla[i];

		if (!pt->rmsprop_initialized)
			pt->RMSProp[i] = a;
		else
			pt->RMSProp[i] = ema2_down(pt->RMSProp[i] * pt->beta +
					a * (pt->one - pt->beta), cs);
	}
	pt->rmsprop_initialized = true;

	for (i = 0; i < EMA2_ORDER; i++) {
		denom = pt->epsilon + pt->RMSProp[i];
		if (denom)
			pt->L[i] -= (pt->nabla[i] * pt->learn_rate) / denom;
	}
}

static void ema2_accumulate(struct xgf_ema2_predictor *pt, long long x)
{
	int n = pt->acc_idx;
	int r = pt->record_idx;
	int k;

	pt->acc_x += x;
	pt->acc_xx[0] += x * x;
	for (k = 1; k <= EMA2_ORDER; k++) {
		if (n < k)
			break;
		pt->acc_xx[k] += pt->x_record[ema2_idx(r, -k)] * x;
	}
	pt->x_record[r] = x;
	if (n < EMA2_ORDER)
		pt->x_front[n] = x;
	pt->record_idx = ema2_idx(r, 1);
}

static void ema2_ar_estimate(struct xgf_ema2_predictor *pt)
{
	int cs = pt->coeff_shift;
	int n = pt->acc_idx;
	long long c[EMA2_ORDER + 1] = {0};
	long long a[EMA2_ORDER + 1] = {0};
	long long tmp[EMA2_ORDER + 1] = {0};
	long long e[EMA2_ORDER + 1] = {0};
	long long one = ema2_up(1, cs);
	long long one2 = ema2_up(1, 2 * cs);
	long long mean = n ? pt->acc_x / n : 0;
	long long edge = 0, sum = 0, thr;
	int k, m, j;

	for (k = 0; k <= EMA2_ORDER; k++) {
		long long dn = n - k;

		if (k) {
			edge += pt->x_front[k - 1] +
				pt->x_record[ema2_idx(pt->record_idx, -k)];
		}
		if (dn)
			c[k] = (pt->acc_xx[k] + (edge - 2 * pt->acc_x +
					mean * dn) * mean) / dn;
	}

	/* Levinson-Durbin */
	a[0] = one;
	e[0] = c[0];
	for (m = 0; m < EMA2_ORDER; m++) {
		long long acc = c[m + 1];
		long long kk, tt;

		for (j = 1; j <= m; j++)
			acc = ema2_down(ema2_up(acc, cs) + c[m + 1 - j] * a[j],
					cs);

		tt = ema2_up(-acc, cs);
		kk = e[m] ? tt / e[m] : tt;

		for (j = 1; j <= m; j++)
			tmp[j] = a[j] + ema2_down(a[m + 1 - j] * kk, cs);
		for (j = 1; j <= m; j++)
			a[j] = tmp[j];
		a[m + 1] = kk;

		e[m + 1] = ema2_down(ema2_down(one2 - kk * kk, cs) * e[m], cs);
	}

	for (j = 0; j < EMA2_ORDER; j++) {
		pt->rho[j] = ema2_up(-a[j + 1], cs);
		sum -= a[j + 1];
	}
	if (sum) {
		long long as = sum < 0 ? -sum : sum;

		for (j = 0; j < EMA2_ORDER; j++)
			pt->rho[j] /= as;
	}

	thr = ema2_up(e[2] - e[8], cs);
	if (pt->ar_error_diff * c[0] < thr) {
		pt->ar_coeff_valid = pt->ar_coeff_sum < sum;
	} else {
		pt->ar_coeff_valid = false;
	}

	if (pt->ar_coeff_valid &&
	    pt->invalid_input_cnt <= (unsigned int)pt->invalid_th) {
		for (j = 0; j < EMA2_ORDER; j++)
			pt->L[j] = pt->rho[j];
	}
	pt->invalid_input_cnt = 0;

	pt->acc_idx = 0;
	pt->acc_x = 0;
	memset(pt->acc_xx, 0, sizeof(pt->acc_xx));
	memset(pt->x_front, 0, sizeof(pt->x_front));
}

long long xgf_ema2_predict(struct xgf_ema2_predictor *pt, long long X)
{
	long long acc = 0;
	int cs, i;

	if (!pt)
		return 0;

	pt->err_code = 0;
	if (X >> 25) {
		pt->err_code = 2;
		return 0;
	}
	cs = pt->coeff_shift;

	if (X == 0) {
		X = pt->x_record[ema2_idx(pt->record_idx, -1)];
		pt->invalid_input_cnt++;
		pt->skip_grad_update_cnt = EMA2_ORDER - 1;
	} else if (pt->skip_grad_update_cnt) {
		pt->skip_grad_update_cnt--;
	} else {
		ema2_gradient_update(pt, X);
	}

	if (!pt->ar_coeff_enable) {
		pt->x_record[pt->record_idx] = X;
		pt->record_idx = ema2_idx(pt->record_idx, 1);
	} else {
		if (pt->acc_idx < pt->ar_coeff_frames) {
			ema2_accumulate(pt, X);
		} else {
			pt->x_record[pt->record_idx] = X;
			pt->record_idx = ema2_idx(pt->record_idx, 1);
		}
		pt->acc_idx++;
	}
	pt->t++;

	if (pt->ar_coeff_enable && pt->acc_idx == pt->ar_coeff_frames)
		ema2_ar_estimate(pt);

	for (i = 0; i < EMA2_ORDER; i++) {
		if (!pt->x_record_initialized && pt->t <= i)
			acc += pt->x_record[0] * pt->L[i];
		else
			acc += pt->x_record[ema2_idx(pt->record_idx, -1 - i)] *
				pt->L[i];
	}
	if (!pt->x_record_initialized && pt->t > 7)
		pt->x_record_initialized = true;

	pt->xt_last = ema2_down(acc, cs);
	if (pt->xt_last < 0) {
		pt->err_code = 1;
		pt->invalid_negative_output_cnt++;
		return pt->xt_last_valid;
	}
	pt->xt_last_valid = pt->xt_last;
	return pt->xt_last;
}

void xgf_ema2_init(struct xgf_ema2_predictor *pt)
{
	static const long long l_init[EMA2_ORDER] = {
		0x800, 0x400, 0x200, 0x100, 0x80, 0x40, 0x20, 0x10 };
	static const long long w_init[EMA2_ORDER] = {
		0x73, 0xbf, 0x13f, 0x213, 0x375, 0x5c3, 0x99a, 0x1000 };

	if (!pt)
		return;

	pt->learn_rate = 12;
	pt->beta = 0xe66;
	pt->epsilon = 1;
	pt->alpha = 0x800;
	pt->mu = 0;
	pt->one = 0x1000;
	memcpy(pt->L, l_init, sizeof(l_init));
	memcpy(pt->W, w_init, sizeof(w_init));
	pt->acc_x = 0;
	pt->record_idx = 0;
	pt->xt_last = 0;
	pt->xt_last_valid = 0;
	pt->ar_error_diff = 0x400;
	pt->ar_coeff_sum = 0xb33;
	pt->ar_coeff_enable = true;
	pt->ar_coeff_frames = 200;
	pt->acc_idx = 0;
	pt->coeff_shift = 12;
	pt->order = EMA2_ORDER;
	pt->t = 0;
	pt->ar_coeff_valid = false;
	pt->invalid_th = 5;
	pt->invalid_input_cnt = 0;
	pt->invalid_negative_output_cnt = 0;
	pt->skip_grad_update_cnt = 8;
	pt->rmsprop_initialized = false;
	pt->x_record_initialized = false;
	pt->err_code = 0;
}
