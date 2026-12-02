# 稳定计时开始：记录条件首次满足的时间


# 稳定计时开始：记录条件首次满足的时间
def record_hold_sample(condition, now, since):

    if not condition:
        return None, None
    if since is None:
        since = now
    return since, now


# 连续样本判定：检查新鲜数据是否覆盖要求的稳定时段
def held_samples(fresh, since, last_sample_at, duration_s):
    return bool(
        fresh
        and since is not None
        and last_sample_at is not None
        and last_sample_at > since
        and (last_sample_at - since).to_sec() >= duration_s
    )

