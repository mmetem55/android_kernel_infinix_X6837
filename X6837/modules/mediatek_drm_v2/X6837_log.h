#ifndef X6837_LOG_H
#define X6837_LOG_H
extern int X6837_log;
#define X6837_PR(fmt, ...) \
	do { if (X6837_log) pr_info(fmt, ##__VA_ARGS__); } while (0)
#endif
